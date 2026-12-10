Disclaimer: This program was built in python by Claude Sonnet 5.5

What it does:
This program was built to control a DJI Robomaster EP over Wi-Fi with a wired or wireless controller.

How to install:
Go to the releases tab on the right in GitHub and download the latest RoboMasterController.zip file
(That zip contains the RoboMasterController.exe file once you extract it.)

How to use:
1. Connect your wired or wireless controller to you computer of choice.
   (If your controller is not Xbox layout, you can calibrate it in the input setup tab once the program is open.)
   (If your computer is identifying the wrong controller you can change the input device in the drop down at the top of the program.)

3. Launch the RoboMasterController.exe file and wait for it to load.

4. Connect to your Robomaster:
   - Turn on the Robomaster.
   - Make sure the intelligent controller on the back is set to Wi-Fi/direct connection mode.
   - Find the Robomaster's Wi-Fi on your computer (will show up in Wi-Fi as RMEP-XXXXXX).
   - Type password for Wi-Fi (The default password is 12341234).
   - Once the Wi-Fi is connected the the Robomaster has made a sound confirming the connection you can click the connect button in the program.
   - Once connected in the program you will see the Robomaster's stats in the status tab such as battery and you will see the camera feed.

5. Now that your Robomaster is connected and your controller is connected you should be able to control the Robomaster.
   (To see what each trigger, bumper, button, joystick, and d-pad button do, see the controls tab.)

6. OPTIONAL: If you have servos connected to the 1-6 PWM ports on the back of the Robomaster, those servos can be setup
   and put on different buttons on the controller in the Servos (PWM) tab.

Current Issues:
Some issues I have seen while using the program are the program crashing when trying to move the arm. The program has also crashed after a little
while of driving around. I don't know if these problems are just because of the computer I am using currently not being powerful enough, but the
goal is to get it optimised enough to work without crashing and with low latency.
