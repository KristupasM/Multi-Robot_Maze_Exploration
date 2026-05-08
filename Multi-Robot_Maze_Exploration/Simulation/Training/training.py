from __future__ import annotations
import argparse
from pathlib import Path
import sys
import os
import math
import statistics
from collections import deque
from typing import List
import ray
from ray.rllib.algorithms.callbacks import DefaultCallbacks
from ray.rllib.algorithms.ppo import PPOConfig
from ray.rllib.models import ModelCatalog
from ray.rllib.models.torch.torch_modelv2 import TorchModelV2
from ray.tune.registry import register_env
import torch
import torch.nn as nn
PROJECT_ROOT = Path(__file__).resolve().parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.append(str(PROJECT_ROOT))

os.environ.setdefault("RAY_EVENT_STATS_ENABLED", "0")
os.environ.setdefault("RAY_USAGE_STATS_ENABLED", "0")

from environment import envCreator

ENV_NAME = "MultiRobotMaze-v0"


class MaskedCNNModel(TorchModelV2, nn.Module):

    def __init__(self, obs_space, action_space, num_outputs, model_config, name):
 
        TorchModelV2.__init__(self, obs_space, action_space, num_outputs, model_config, name)
        nn.Module.__init__(self)

        dict_space = getattr(obs_space, "original_space", obs_space)
        spatial_shape = dict_space["obs"].shape
        H, W, in_channels = spatial_shape
        self._spatial_shape = spatial_shape
        self._num_actions = num_outputs

        self.cnn = nn.Sequential(
            nn.Conv2d(in_channels, 32, kernel_size=3, stride=1, padding=1),
            nn.ReLU(),
            nn.Conv2d(32, 64, kernel_size=3, stride=1, padding=1),
            nn.ReLU(),
            nn.Conv2d(64, 64, kernel_size=H, stride=1, padding=0),
            nn.ReLU(),
        )
        cnn_out = 64

        hiddens = model_config.get("fcnet_hiddens", [256, 256])

        p_layers: list = []
        prev = cnn_out
        for h in hiddens:
            p_layers += [nn.Linear(prev, h), nn.ReLU()]
            prev = h
        p_layers.append(nn.Linear(prev, num_outputs))
        self.policy_head = nn.Sequential(*p_layers)

        v_layers: list = []
        prev = cnn_out
        for h in hiddens:
            v_layers += [nn.Linear(prev, h), nn.ReLU()]
            prev = h
        v_layers.append(nn.Linear(prev, 1))
        self.value_head = nn.Sequential(*v_layers)

        self._value_out = None

    def forward(self, input_dict, state, seq_lens):

        raw = input_dict["obs"]
        if isinstance(raw, dict):
            obs = raw["obs"].float()
            action_mask = raw["action_mask"].float()
        else:

            B = raw.shape[0]
            n = self._num_actions
            action_mask = raw[:, :n].float()
            H, W, C = self._spatial_shape
            obs = raw[:, n:].reshape(B, H, W, C).float()

        x = self.cnn(obs.permute(0, 3, 1, 2)).flatten(1)

        self._value_out = self.value_head(x).squeeze(1)

        logits = self.policy_head(x) 
        inf_mask = torch.clamp(torch.log(action_mask + 1e-10), min=-1e9)
        return logits + inf_mask, state

    def value_function(self):
        return self._value_out


ModelCatalog.register_custom_model("masked_cnn", MaskedCNNModel)


def parseArgs():

    parser = argparse.ArgumentParser(description="Train a centralized PPO policy on the random maze env")
    parser.add_argument("--grid", type=int, default=8)
    parser.add_argument("--robots", type=int, default=3)
    parser.add_argument("--max-steps", type=int, default=1024)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--iterations", type=int, default=500)
    parser.add_argument("--num-workers", type=int, default=3)
    parser.add_argument("--num-gpus", type=float, default=0.0)
    parser.add_argument("--log-dir", type=str, default="mappo_runs2")
    parser.add_argument("--checkpoint", type=str, default=None, help="Path to checkpoint to resume from")
    parser.add_argument("--checkpoint-every", type=int, default=50)
    parser.add_argument("--log-every", type=int, default=10)
    parser.add_argument("--log-window", type=int, default=20)
    parser.add_argument("--lr", type=float, default=5e-5)
    parser.add_argument("--entropy-coeff", type=float, default=None, help="Entropy regularisation coefficient (default: 0.05; stage 1 preset: 0.005)")
    parser.add_argument("--vf-clip-param", type=float, default=30.0)
    parser.add_argument("--vf-loss-coeff", type=float, default=5.0)
    parser.add_argument("--train-batch-size", type=int, default=16000)
    parser.add_argument("--num-epochs", type=int, default=10)
    parser.add_argument("--gamma", type=float, default=0.99)
    parser.add_argument("--lambda", dest="lambda_", type=float, default=0.95)
    parser.add_argument("--kl-coeff", type=float, default=0.2, help="KL penalty coefficient (0.0 to disable KL loss)")
    parser.add_argument("--grad-clip", type=float, default=40.0, help="Global gradient norm clip value")
    parser.add_argument(
        "--curriculum", action="store_true",
        help="Enable wall-removal curriculum: start with open mazes, progress to full perfect mazes"
    )
    parser.add_argument("--eval-every", type=int, default=50,
        help="Run a greedy (exploration-off) evaluation pass every N iterations; 0 to disable")
    parser.add_argument("--eval-episodes", type=int, default=20,
        help="Number of episodes per greedy evaluation pass")
    parser.add_argument("--frontier-shaping", type=float, default=None, help="BFS frontier shaping coefficient (default: env default 0.05)")
    parser.add_argument("--visited-penalty", type=float, default=None, help="Per-step penalty for revisiting a cell (default: 0.0 disabled)")
    parser.add_argument("--full-coverage-bonus", type=float, default=None, help="Flat bonus for reaching 100%% coverage (default: 5.0)")
    parser.add_argument("--efficiency-bonus", type=float, default=None, help="Bonus scaled by steps remaining when 100%% coverage is hit (default: 0.0)")
    parser.add_argument("--step-penalty", type=float, default=None, help="Global per-step time penalty (default: -0.01; set to 0.0 to disable)")
    parser.add_argument("--shaping-gamma", type=float, default=None, help="Discount used in frontier shaping potential (default: 0.99; set to match --gamma)")
    parser.add_argument(
        "--stage", type=int, default=None, choices=[1, 2],
        help=(
            "Staged training preset: "
            "1=coverage-first (full_coverage_bonus=10, efficiency_bonus=0, entropy_coeff=0.005); "
            "2=efficiency (full_coverage_bonus=5, efficiency_bonus=3.0, visited_cell_penalty=-0.02). "
            "Individual reward/training flags override these defaults."
        ),
    )
    return parser.parse_args()


def _percentile(values: List[float], q: float) -> float:

    if not values:
        return float("nan")
    if q <= 0:
        return min(values)
    if q >= 1:
        return max(values)
    sorted_vals = sorted(values)
    pos = q * (len(sorted_vals) - 1)
    lower = math.floor(pos)
    upper = math.ceil(pos)
    if lower == upper:
        return sorted_vals[int(pos)]
    frac = pos - lower
    return sorted_vals[lower] + (sorted_vals[upper] - sorted_vals[lower]) * frac


@ray.remote
class CurriculumController:

    def __init__(self, wall_removal: int):
        self._wall_removal = wall_removal

    def get(self) -> int:
        return self._wall_removal

    def set(self, n: int) -> None:
        self._wall_removal = max(0, int(n))


def main():

    args = parseArgs()
    env_config = {
        "grid_size": args.grid,
        "num_robots": args.robots,
        "max_steps": args.max_steps,
        "seed": args.seed,
    }
    if args.curriculum:
        env_config["wall_removal_extra"] = 3
        print("[Curriculum] Enabled. Phase 1: wall_removal_extra=3 (moderately open mazes)")

    if args.stage == 1:
        print("[Stage 1] Coverage-first: full_coverage_bonus=10.0, efficiency_bonus=0.0, entropy_coeff=0.01")
        _stage_reward_defaults = {"full_coverage_bonus": 10.0, "efficiency_bonus": 0.0}
        effective_entropy_coeff = args.entropy_coeff if args.entropy_coeff is not None else 0.01
    elif args.stage == 2:
        print("[Stage 2] Efficiency: full_coverage_bonus=5.0, efficiency_bonus=3.0, visited_cell_penalty=-0.02, step_penalty=-0.01, turn_penalty=-0.01, entropy_coeff=0.001")
        _stage_reward_defaults = {"full_coverage_bonus": 5.0, "efficiency_bonus": 3.0, "visited_cell_penalty": -0.02, "step_penalty": -0.01, "turn_penalty": -0.01}
        effective_entropy_coeff = args.entropy_coeff if args.entropy_coeff is not None else 0.001
    else:
        _stage_reward_defaults = {}
        effective_entropy_coeff = args.entropy_coeff if args.entropy_coeff is not None else 0.05

    reward_overrides: dict = dict(_stage_reward_defaults)
    if args.frontier_shaping is not None:
        reward_overrides["frontier_shaping"] = args.frontier_shaping
    if args.visited_penalty is not None:
        reward_overrides["visited_cell_penalty"] = args.visited_penalty
    if args.full_coverage_bonus is not None:
        reward_overrides["full_coverage_bonus"] = args.full_coverage_bonus
    if args.efficiency_bonus is not None:
        reward_overrides["efficiency_bonus"] = args.efficiency_bonus
    if args.step_penalty is not None:
        reward_overrides["step_penalty"] = args.step_penalty
    if args.shaping_gamma is not None:
        reward_overrides["shaping_gamma"] = args.shaping_gamma
    else:
        reward_overrides["shaping_gamma"] = args.gamma
    if reward_overrides:
        env_config["reward_weights"] = reward_overrides
        print(f"[Reward] Overrides: {reward_overrides}")

    base_output_dir = Path(args.log_dir)
    base_output_dir.mkdir(parents=True, exist_ok=True)
    next_index = 1
    for child in base_output_dir.iterdir():
        if child.is_dir() and child.name.startswith("run"):
            suffix = child.name[3:]
            if suffix.isdigit():
                next_index = max(next_index, int(suffix) + 1)
    run_dir = base_output_dir / f"run{next_index}"
    run_dir.mkdir(parents=True, exist_ok=False)
    checkpoint_root = run_dir / "checkpoints"
    checkpoint_root.mkdir(parents=True, exist_ok=True)
    print(f"Starting training run {run_dir.name} in {run_dir}")
    (run_dir / "episodes").mkdir(parents=True, exist_ok=True)
    env_config["trajectory_save_dir"] = str(run_dir)

    curriculum_actor_name = f"curriculum_ctrl_{run_dir.name}"
    if args.curriculum:
        env_config["curriculum_actor_name"] = curriculum_actor_name
        print(f"[Curriculum] Actor name: {curriculum_actor_name}")

    register_env(ENV_NAME, lambda config: envCreator({**env_config, **config}))

    config = (
        PPOConfig()
        .environment(env=ENV_NAME, env_config=env_config)
        .framework("torch")
        .api_stack(enable_rl_module_and_learner=False, enable_env_runner_and_connector_v2=False)
        .training(
            model={

                "custom_model": "masked_cnn",
                "fcnet_hiddens": [256, 256],
                "_disable_preprocessor_api": True,
            },
            vf_loss_coeff=args.vf_loss_coeff,
            entropy_coeff=effective_entropy_coeff,
            gamma=args.gamma,
            lambda_=args.lambda_,
            lr=args.lr,
            clip_param=0.2,
            kl_coeff=args.kl_coeff,
            vf_clip_param=args.vf_clip_param,
            train_batch_size=args.train_batch_size,
            minibatch_size=512,
            num_epochs=args.num_epochs,
            grad_clip=args.grad_clip,
        )
        .env_runners(
            num_env_runners=args.num_workers,
            rollout_fragment_length=200,
            preprocessor_pref=None,
        )
        .resources(num_gpus=args.num_gpus)
        .callbacks(CoverageCallback)
    )
    if args.curriculum:
        config = config.callbacks(CurriculumCallback)

    algo = config.build()
    if args.checkpoint:
        algo.restore(args.checkpoint)
        print(f"Restored from checkpoint: {args.checkpoint}")

    if args.curriculum:
        CurriculumController.options(
            name=curriculum_actor_name, lifetime="detached",
        ).remote(env_config["wall_removal_extra"])
    reward_window: deque[float] = deque(maxlen=max(1, args.log_window))
    coverage_window: deque[float] = deque(maxlen=max(1, args.log_window))
    success_window: deque[float] = deque(maxlen=max(1, args.log_window))

    def _greedy_eval(n_episodes: int) -> dict:

        from Simulation.Training.environment import MultiRobotMazeEnv
        policy = algo.get_policy()
        eval_env = MultiRobotMazeEnv(**{k: v for k, v in env_config.items()
                                        if k != "trajectory_save_dir"})
        successes = 0
        coverages = []
        steps_on_success = []
        for _ in range(n_episodes):
            obs, _ = eval_env.reset()
            done = False
            ep_steps = 0
            while not done:
                action, _, _ = policy.compute_single_action(obs, explore=False)
                obs, _, term, trunc, info = eval_env.step(action)
                ep_steps += 1
                done = term or trunc
            cov = info.get("coverage", 0.0)
            coverages.append(cov)
            if cov >= 1.0:
                successes += 1
                steps_on_success.append(ep_steps)
        eval_env.close()
        result: dict = {
            "success_rate": successes / n_episodes,
            "coverage_mean": sum(coverages) / len(coverages),
        }
        if steps_on_success:
            result["steps_mean"] = sum(steps_on_success) / len(steps_on_success)
            result["steps_p50"] = _percentile(steps_on_success, 0.50)
            result["steps_p90"] = _percentile(steps_on_success, 0.90)
        else:
            result["steps_mean"] = float("nan")
            result["steps_p50"] = float("nan")
            result["steps_p90"] = float("nan")
        return result

    for iteration in range(1, args.iterations + 1):
        result = algo.train()
        if iteration % args.log_every == 0 or iteration == 1:
            reward = result.get("episode_reward_mean")
            if reward is None:
                reward = result.get("env_runners", {}).get("episode_reward_mean")
            if reward is None:
                reward = (
                    result.get("env_runners", {})
                    .get("policy_reward_mean", {})
                    .get("default_policy", 0.0)
                )
            coverage = result.get("custom_metrics", {}).get("coverage_mean", float("nan"))
            if math.isnan(coverage):
                coverage = result.get("env_runners", {}).get("custom_metrics", {}).get("coverage_mean", float("nan"))
            success = result.get("custom_metrics", {}).get("success_mean", float("nan"))
            if math.isnan(success):
                success = result.get("env_runners", {}).get("custom_metrics", {}).get("success_mean", float("nan"))
            if not math.isnan(reward):
                reward_window.append(reward)
            if not math.isnan(coverage):
                coverage_window.append(coverage)
            if not math.isnan(success):
                success_window.append(success)
            reward_avg = sum(reward_window) / len(reward_window) if reward_window else float("nan")
            coverage_avg = sum(coverage_window) / len(coverage_window) if coverage_window else float("nan")
            success_avg = sum(success_window) / len(success_window) if success_window else float("nan")
            hist_rewards = (
                result.get("env_runners", {})
                .get("hist_stats", {})
                .get("episode_reward", [])
            )
            if hist_rewards:
                median_reward = statistics.median(hist_rewards)
                p25 = _percentile(hist_rewards, 0.25)
                p75 = _percentile(hist_rewards, 0.75)
            else:
                median_reward = float("nan")
                p25 = float("nan")
                p75 = float("nan")
            print(
                "Iteration {}: reward={:.3f} (avg={:.3f}, median={:.3f}, p25={:.3f}, p75={:.3f}) "
                "coverage={:.3f} (avg={:.3f}) success={:.3f} (avg={:.3f})".format(
                    iteration,
                    reward,
                    reward_avg,
                    median_reward,
                    p25,
                    p75,
                    coverage,
                    coverage_avg,
                    success,
                    success_avg,
                )
            )
        if iteration % args.checkpoint_every == 0 or iteration == args.iterations:
            checkpoint_path = algo.save(checkpoint_dir=str(checkpoint_root))
            print(f"Saved checkpoint to {checkpoint_path}")
        if args.eval_every > 0 and (iteration % args.eval_every == 0 or iteration == args.iterations):
            try:
                ev = _greedy_eval(args.eval_episodes)
                print(
                    "  [EVAL greedy/{} eps] success={:.3f} coverage={:.3f} "
                    "steps_mean={:.1f} steps_p50={:.1f} steps_p90={:.1f}".format(
                        args.eval_episodes,
                        ev["success_rate"], ev["coverage_mean"],
                        ev["steps_mean"], ev["steps_p50"], ev["steps_p90"],
                    )
                )
            except Exception as _e:
                print(f"  [EVAL] skipped: {_e}")

    ray.shutdown()


class CoverageCallback(DefaultCallbacks):

    def on_episode_end(self, *, worker, base_env, policies, episode, env_index, **kwargs):

        info = episode.last_info_for()
        if info and "coverage" in info:
            episode.custom_metrics["coverage"] = info["coverage"]
            episode.custom_metrics["success"] = float(info["coverage"] >= 1.0)
        else:
            for agent_id in episode.get_agents():
                info = episode.last_info_for(agent_id)
                if info and "coverage" in info:
                    episode.custom_metrics["coverage"] = info["coverage"]
                    episode.custom_metrics["success"] = float(info["coverage"] >= 1.0)
                    break
        try:
            envs = base_env.get_sub_environments()
            if env_index < len(envs):
                env = envs[env_index]
                save_dir = getattr(env, "_trajectory_save_dir", None)
                if save_dir and hasattr(env, "get_episode_data"):
                    import pickle, time as _time
                    ep_dir = Path(save_dir) / "episodes"
                    ep_dir.mkdir(parents=True, exist_ok=True)
                    fname = ep_dir / f"ep_{int(_time.time() * 1000)}_{env_index}.pkl"
                    with open(fname, "wb") as _f:
                        pickle.dump(env.get_episode_data(), _f)
                    ep_files = sorted(ep_dir.glob("ep_*.pkl"), key=lambda p: p.stat().st_mtime)
                    for old in ep_files[:-30]:
                        try:
                            old.unlink()
                        except Exception as e:
                            print(f"[WARN] Could not delete old episode file {old}: {e}")
        except Exception as e:
            print(f"[WARN] Episode trajectory save failed: {e}")


_CURRICULUM_PHASES = [
    (3, "Phase-1 medium", 0.90),
    (0, "Phase-2 hard",   None),
]
_CURRICULUM_WINDOW = 20


class CurriculumCallback(CoverageCallback):

    def __init__(self):
        super().__init__()
        self._phase: int = 0
        self._success_history: deque = deque(maxlen=_CURRICULUM_WINDOW)
        self._actor_name: str | None = None

    def on_train_result(self, *, trainer=None, algorithm=None, result, **kwargs):

        if self._actor_name is None:
            try:
                algo = algorithm or trainer
                cfg = algo.config.env_config if hasattr(algo.config, "env_config") else {}
                self._actor_name = cfg.get("curriculum_actor_name", "curriculum_ctrl")
            except Exception:
                self._actor_name = "curriculum_ctrl"
        success = (
            result.get("env_runners", {})
            .get("custom_metrics", {})
            .get("success_mean", float("nan"))
        )
        if math.isnan(success):
            return

        self._success_history.append(success)
        if len(self._success_history) < _CURRICULUM_WINDOW:
            return

        _, label, threshold = _CURRICULUM_PHASES[self._phase]
        if threshold is None:
            return

        avg_success = sum(self._success_history) / len(self._success_history)
        if avg_success >= threshold:
            self._phase += 1
            new_removal, new_label, _ = _CURRICULUM_PHASES[self._phase]
            print(
                f"[Curriculum] Advancing from {label} → {new_label} "
                f"(avg_success_rate={avg_success:.4f} >= {threshold:.3f}, "
                f"wall_removal_extra={new_removal})"
            )
            self._success_history.clear()

            try:
                ctrl = ray.get_actor(self._actor_name)
                ray.get(ctrl.set.remote(new_removal))
            except Exception as e:
                print(f"[Curriculum] Warning: could not update controller: {e}")


if __name__ == "__main__":
    main()
