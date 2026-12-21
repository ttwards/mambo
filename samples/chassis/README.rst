.. zephyr:code-sample:: chassis
   :name: Chassis Driver Sample
   :relevant-api: chassis_driver_api

   Control a robot chassis using SBUS input and the chassis subsystem.

Overview
********

This sample application demonstrates how to use the Chassis subsystem API to control a robot chassis.
It reads control signals from an SBUS receiver and maps them to chassis velocity commands:

*   **Channel 3 (Left Stick Vertical):** Controls X-axis speed (Forward/Backward)
*   **Channel 1 (Left Stick Horizontal):** Controls Y-axis speed (Left/Right strafing)
*   **Channel 0 (Right Stick Horizontal):** Controls rotational speed (Yaw rate)

The chassis driver reads three M3508 drive motors and three GM6020 steering motors on CAN2.
The application logs the measured body velocity from ``chassis_get_status()`` every 500 ms.
The URDF model uses metres, with X forward, Y left and Z up.

Requirements
************

*   A board with support for the Chassis subsystem and SBUS (e.g., RoboMaster Board C).
*   The three swerve modules defined in ``boards/robomaster_board_c.overlay`` and ``robot.urdf``.
*   An SBUS receiver connected to the board's specified UART/SBUS pin.
*   Motors and IMU sensors properly configured in the devicetree.

Building and Running
********************

Install the model generator dependencies from the Mambo root directory:

.. code-block:: console

   python -m pip install -r scripts/urdf/requirements.txt

Build for ``robomaster_board_c``:

.. zephyr-app-commands::
   :zephyr-app: samples/chassis
   :board: robomaster_board_c
   :goals: build
   :compact:

Usage
*****

1.  Connect the SBUS receiver and motors to the board.
2.  Power on the board and the remote controller.
3.  The chassis should respond to the joystick movements on the remote controller.

   *   Pushing the left stick up/down moves the chassis forward/backward.
   *   Pushing the left stick left/right moves the chassis left/right.
   *   Pushing the right stick left/right rotates the chassis.
