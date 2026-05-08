# Multi-Robot Maze Exploration

A multi-robot maze exploration system. Three robots explore an unknown grid maze cooperatively using a frontier-based exploration strategy with collision avoidance.

The project has two independent implementations that share the same exploration logic:

| Folder | Purpose |
|--------|---------|
| `Simulation/` | [Webots](https://cyberbotics.com/) digital twin: runs entirely in software |
| `Hardware/` | Real-robot deployment: communicates with Arduino-based robots over TCP |

---

## Project Structure

```
Multi-Robot_Maze_Exploration/
├── Simulation/
│   ├── centralController.py   
│   ├── robotAgent.py          
│   ├── my_controller.py       
│   ├── comms.py               
│   ├── protocol.py                       
│   ├── utils.py               
│   ├── algorithms/
│   │   ├── dfs.py             
│   │   ├── frontier.py        
│   │   ├── tremaux.py         
│   │   └── ppo.py             
│   ├── mapping/
│   │   ├── mazeMap.py         
│   │   └── config.py          
│   ├── Training/
│   │   ├── environment.py     
│   │   ├── randomMaze.py      
│   │   └── training.py        
│   └── config/
│       └── controllerDefaults.json   
│
└── Hardware/
    ├── main.py                
    ├── controller.py          
    ├── coordination.py        
    ├── frontier.py            
    ├── mazeMap.py             
    ├── webUI.py               
    ├── config.py             
    └── Thesis.ino             
```

## Algorithms

| Name | Key | Description |
|------|-----|-------------|
| Frontier | `frontier` | BFS-based, always targets the nearest unvisited cell |
| DFS | `dfs` | Stack-based depth-first search with backtracking |
| Trémaux | `tremaux` | Edge-marking algorithm avoiding previously traversed passages |
| MAPPO | `ppo` | Multi-agent PPO (requires trained checkpoint and `ray[rllib]`) |
