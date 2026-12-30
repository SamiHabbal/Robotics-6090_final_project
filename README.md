We were tasked with creating a fully functional autonomous robot to traverse a course with various arm and sensing tasks. It must avoid colliding with the walls of the course, stop at a traffic light, pick up a bottle with the arm, and return through the maze, bringing the bottle back to the starting position. Our team was responsible for picking parts to purchase, designing, fabricating, and assembling the robot.  

Requirements: 

    Fully Autonomous navigation. 

    Programmable arm. 

    Arm should have 6 degrees of freedom. 

    Two-wheel differential drive and a caster. 

    Finish in under 3 minutes, not counting red-light time. 

Constraints: 

    Use of sensors for navigation. 

    Use M3 screws and nuts from the bracket kit to fasten all servo holders 
    securely. 

    $200 budget for additional supplies. 

    Arduino Mega as the controller.

Project Objectives:

Design and build a custom chassis that holds every component and fits a 50 cm corridor with room to turn. 
Control wheel speed such that robot drives straight and turns accurately. 
Combine distance and colour sensors for wall-following, obstacle avoidance, and traffic-light detection. 
Mount and calibrate the 6-DOF arm and pick up the bottle using inverse kinematics or a sensor-guided search. 
Combine everything into one state machine (navigate → traffic light → grab → return → drop off). 
Finish the course in under 3 minutes with no collisions or penalties, while staying under the $200 budget.
