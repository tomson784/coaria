"""ROS 2 adapter: a SIM bridge node hosting a machine-level backend.

Importing this package does not import rclpy. The ROS-free parts (`config`, `buffers`,
`backend`, `convert`, and the shared-memory host of the experimental C++ front-end `shm`,
`shm_host`) can be used and tested without ROS; `mapping` and `bridge` need rclpy and the
`coaria_msgs` interface package (ros2/coaria_msgs, built in docker/Dockerfile.ros2).
Simulation only: the bridge refuses to start outside an explicit SIM ROS domain.
"""
