# Spot Control 
This is a repo that can control the Boston Dynamic Spot robot with XML mission plans. 
We use [an LLM mission planner](https://github.com/ucmercedrobotics/gpt-mission-planner) to generate our XML mission plans from natural language.

## Instructions to Run
1. `make build-image`
2. `make bash` -> This will take you inside the Docker container.
3. `colcon build`
4. `source install/setup.bash`
5. `make mission-interface`

From here, the `mission-interface` node is listening over TCP for XML at the specified port from your config.
By default, the port is `12346` on `localhost`.
If you send the XML to the node, the interface will decompose the XML and begin the mission.
Ensure that all required nodes are online for the interface to communicate with.

## Running Husky Sim
Before running the following, ensure that you run `make vnc` outside the container to spawn the Gazebo forwarding app. You can access this app once it's running at `localhost:8080` in your browser of choice.

From within the container you started above, run the following:
1. `make gazebo`
2. `make nav2`
3. `make localization`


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
