"""Ways for a human to interact with the arm.

* ``shell``         - interactive terminal (used over SSH)
* ``video_stream``  - optional browser preview of the camera + detections

Interfaces only *request* things from the Supervisor and *display* its
status. Adding another interface (web dashboard, gamepad, ROS bridge) means
writing another module like ``shell`` that sends the same request objects.
"""
