# Spot Control
This is a repo that can control the Boston Dynamic Spot robot with XML mission plans.
We use [an LLM mission planner](https://github.com/ucmercedrobotics/gpt-mission-planner) to generate our XML mission plans from natural language.

## Running the Husky Sim

1. `make sim`
2. `open http://localhost:8080/vnc.html`

Note: Run `tmux kill-session` to quit tmux and the simulator.

## Running Manually (e.g., on robot)

1. `make build-image`
2. `make bash` -> This will take you inside the Docker container.
5. `make mission-interface`

## Using It

TLDR:
`nc localhost 12346 < src/mission_interface/example_xmls/move_1_m.xml`

From here, the `mission-interface` node is listening over TCP for XML at the specified port from your config.
By default, the port is `12346` on `localhost`.
If you send the XML to the node, the interface will decompose the XML and begin the mission.
Ensure that all required nodes are online for the interface to communicate with.

<!-- ## LLM Mission Planner

To see more about our mission planner for various robots, see the following paper.

```bibtex
@article{zuzuarregui2025,
  title={Your Paper Title Here},
  author={Your Name and Co-authors},
  journal={Journal/Conference Name},
  year={2025},
  volume={XX},
  pages={XX-XX},
  doi={10.xxxx/xxxxx}
}
```

For more information about the research behind this project, please refer to the paper above.
 -->
