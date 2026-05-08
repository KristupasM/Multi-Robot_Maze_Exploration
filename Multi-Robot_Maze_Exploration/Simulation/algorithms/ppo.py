from __future__ import annotations

import glob
import os
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

_N, _E, _S, _W = 0, 1, 2, 3
_DIR_DELTA: List[Tuple[int, int]] = [(+1, 0), (0, +1), (-1, 0), (0, -1)]

_DEFAULT_RUNS_DIR = os.path.join(os.path.dirname(__file__), "..", "mappo_runs2")


def findLatestCheckpoint(runs_dir: str = _DEFAULT_RUNS_DIR) -> str:

    runs_dir = os.path.abspath(runs_dir)
    candidates: List[Tuple[int, str]] = []
    for path in glob.glob(os.path.join(runs_dir, "run*")):
        name = os.path.basename(path)
        if not (name.startswith("run") and name[3:].isdigit()):
            continue
        ckpt = os.path.join(path, "checkpoints")
        if os.path.isdir(ckpt):
            candidates.append((int(name[3:]), ckpt))
    if not candidates:
        raise FileNotFoundError(
            f"[MAPPO] No run checkpoints found in '{runs_dir}'. "
            "Train a model first with MARL/train_mappo.py."
        )
    candidates.sort(key=lambda x: x[0])
    run_num, ckpt_path = candidates[-1]
    print(f"[MAPPO] Auto-selected checkpoint: run{run_num} → {ckpt_path}")
    return ckpt_path


class MAPPOCoordinator:

    def __init__(
        self,
        checkpoint_path: str,
        grid_size: int,
        num_robots: int,
        max_steps: int,
    ) -> None:
        self.grid_size = grid_size
        self.num_robots = num_robots
        self.max_steps = max_steps
        self._step_count: int = 0
        self._num_joint_actions: int = 4 ** num_robots

        self._robot_index: Dict[str, int] = {}
        self._next_idx: int = 0

        self._ready: Dict[str, object] = {}
        self._pending: Dict[str, int] = {}

        self._policy = None
        self._load_policy(checkpoint_path)


    def _load_policy(self, checkpoint_path: str) -> None:

        sim_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
        if sim_dir not in sys.path:
            sys.path.insert(0, sim_dir)

        from Training.environment import envCreator
        import ray
        from ray.rllib.algorithms.ppo import PPOConfig
        from ray.tune.registry import register_env

        env_name = "MultiRobotMaze-v0"
        env_cfg = {
            "grid_size": self.grid_size,
            "num_robots": self.num_robots,
            "max_steps": self.max_steps,
        }
        register_env(env_name, lambda cfg: envCreator({**env_cfg, **cfg}))

        if not ray.is_initialized():
            ray.init(
                ignore_reinit_error=True,
                num_cpus=1,
                include_dashboard=False,
                log_to_driver=False,
            )

        config = (
            PPOConfig()
            .environment(env=env_name, env_config=env_cfg)
            .framework("torch")
            .api_stack(
                enable_rl_module_and_learner=False,
                enable_env_runner_and_connector_v2=False,
            )
            .training(
                model={
                    "custom_model": "masked_cnn",
                    "fcnet_hiddens": [256, 256],
                    "_disable_preprocessor_api": True,
                },
            )
            .env_runners(num_env_runners=0, preprocessor_pref=None)
        )

        algo = config.build()
        algo.restore(checkpoint_path)
        self._policy = algo.get_policy()
        print(f"[MAPPO] Policy loaded from: {checkpoint_path}")


    def register(self, robot_id: str) -> int:

        if robot_id not in self._robot_index:
            idx = self._next_idx
            self._robot_index[robot_id] = idx
            self._next_idx += 1
            print(f"[MAPPO] Registered '{robot_id}' → MARL index {idx}")
        return self._robot_index[robot_id]


    def requestAction(self, robot_id: str, api) -> Optional[int]:

        if robot_id in self._pending:
            return self._pending.pop(robot_id)

        self._ready[robot_id] = api

        if len(self._ready) < self.num_robots:
            return None

        self._compute_and_distribute()
        return self._pending.pop(robot_id, 0)


    def _compute_and_distribute(self) -> None:

        api = next(iter(self._ready.values()))
        maze_map = api.controller.mazeMap
        states = api.controller.states

        obs_tensor = self._build_obs(maze_map, states)
        action_mask = self._build_action_mask(maze_map, states)

        obs_dict = {"obs": obs_tensor, "action_mask": action_mask}
        joint_action, _, _ = self._policy.compute_single_action(
            obs_dict, explore=False
        )
        joint_action = int(joint_action)
        self._step_count += 1

        for robot_id, idx in self._robot_index.items():
            self._pending[robot_id] = (joint_action // (4 ** idx)) % 4

        self._ready.clear()

    def _build_obs(self, maze_map, states: dict) -> np.ndarray:

        g = self.grid_size
        n_ch = 6 + self.num_robots
        tensor = np.zeros((g, g, n_ch), dtype=np.float32)

        for r in range(g):
            for c in range(g):
                cell = maze_map.cell(r, c)
                if cell.visited:
                    tensor[r, c, 0] = 1.0
                    tensor[r, c, 1] = max(0.0, float(cell.walls[_N]))
                    tensor[r, c, 2] = max(0.0, float(cell.walls[_E]))
                    tensor[r, c, 3] = max(0.0, float(cell.walls[_S]))
                    tensor[r, c, 4] = max(0.0, float(cell.walls[_W]))

        for robot_id, idx in self._robot_index.items():
            state = states.get(robot_id)
            if state is None or idx >= self.num_robots:
                continue
            r, c = state.cell
            h = int(state.heading) % 4
            tensor[r, c, 5 + idx] = (h + 1) / 4.0

        time_remaining = max(0.0, (self.max_steps - self._step_count) / self.max_steps)
        tensor[:, :, 5 + self.num_robots] = time_remaining

        return tensor

    def _build_action_mask(self, maze_map, states: dict) -> np.ndarray:

        robot_poses: Dict[int, Tuple[int, int, int]] = {}
        for robot_id, idx in self._robot_index.items():
            state = states.get(robot_id)
            if state and idx < self.num_robots:
                robot_poses[idx] = (
                    state.cell[0],
                    state.cell[1],
                    int(state.heading) % 4,
                )

        g = self.grid_size
        mask = np.ones(self._num_joint_actions, dtype=np.float32)
        current_positions: Dict[int, Tuple[int, int]] = {
            idx: (pose[0], pose[1]) for idx, pose in robot_poses.items()
        }

        for joint in range(self._num_joint_actions):
            individual_actions = [(joint // (4 ** i)) % 4 for i in range(self.num_robots)]

            pending: Dict[int, Tuple[int, int]] = {}
            wall_conflict = False
            for idx, act in enumerate(individual_actions):
                if act != 1:
                    continue
                pose = robot_poses.get(idx)
                if pose is None:
                    continue
                r, c, h = pose
                dr, dc = _DIR_DELTA[h]
                tr, tc = r + dr, c + dc
                if not (0 <= tr < g and 0 <= tc < g):
                    wall_conflict = True
                    break

                if maze_map.cell(r, c).walls[h] == 1:
                    wall_conflict = True
                    break
                pending[idx] = (tr, tc)

            if wall_conflict:
                mask[joint] = 0.0
                continue

            if not pending:
                continue

            target_count: Dict[Tuple[int, int], int] = {}
            for tgt in pending.values():
                target_count[tgt] = target_count.get(tgt, 0) + 1
            if any(v > 1 for v in target_count.values()):
                mask[joint] = 0.0
                continue

            pos_to_robot: Dict[Tuple[int, int], int] = {
                pos: ridx for ridx, pos in current_positions.items()
            }
            swap_found = False
            for idx, tgt in pending.items():
                other = pos_to_robot.get(tgt)
                if (other is not None and other in pending
                        and pending[other] == current_positions.get(idx)):
                    swap_found = True
                    break
            if swap_found:
                mask[joint] = 0.0
                continue

            robot_targets = dict(pending)
            while True:
                moving = set(robot_targets.keys())
                stationary_cells = {
                    pos for ridx, pos in current_positions.items() if ridx not in moving
                }
                newly_blocked = {
                    ridx for ridx, tgt in robot_targets.items() if tgt in stationary_cells
                }
                if not newly_blocked:
                    break
                for ridx in newly_blocked:
                    del robot_targets[ridx]
            if len(robot_targets) < len(pending):
                mask[joint] = 0.0

        return mask



class MAPPOPlanner:

    _coordinator: Optional[MAPPOCoordinator] = None

    def __init__(self, api) -> None:
        self.api = api
        self.robot_id = api.robotId()

        if MAPPOPlanner._coordinator is None:
            MAPPOPlanner._coordinator = self._init_coordinator(api)

        self._coord: MAPPOCoordinator = MAPPOPlanner._coordinator
        self._coord.register(self.robot_id)

    @staticmethod
    def _init_coordinator(api) -> MAPPOCoordinator:

        args: dict = getattr(api.controller, "args", {})

        grid_size = int(args.get("grid", 5))
        num_robots = int(args.get("robots", 3))
        max_steps = int(args.get("max_steps", 200))

        checkpoint_path = args.get("mappo_checkpoint")
        if checkpoint_path is None:
            runs_dir_raw = args.get("mappo_runs_dir", _DEFAULT_RUNS_DIR)
            runs_dir = os.path.abspath(runs_dir_raw)
            checkpoint_path = findLatestCheckpoint(runs_dir)
        else:
            checkpoint_path = os.path.abspath(checkpoint_path)

        print(
            f"[MAPPO] Initialising coordinator — grid={grid_size}, "
            f"robots={num_robots}, max_steps={max_steps}"
        )
        return MAPPOCoordinator(
            checkpoint_path=checkpoint_path,
            grid_size=grid_size,
            num_robots=num_robots,
            max_steps=max_steps,
        )


    def step(self) -> None:

        action = self._coord.requestAction(self.robot_id, self.api)
        if action is None:
            return

        _, _, heading = self.api.pose()

        if action == 0:
            pass
        elif action == 1:
            self.api.driveOneCell()
        elif action == 2:
            self.api.turnToHeading((heading + 3) % 4)
        elif action == 3:
            self.api.turnToHeading((heading + 1) % 4)

    def stop(self) -> None:
        pass
