// header files
#include "globals.hpp" //contains motor definitions, other libraries, and global variables
#include "AutonSelector.hpp" // contains how to select a specific path
#include "Autonomous_Paths.hpp" // Contains the different autonomous paths
#include <atomic>

// creates autonSelector object
AutonSelector autonSelector;

void on_center_button() {}	

void initialize() {
    chassis.calibrate(); // calibrate sensors
    pros::screen::erase();
    pros::delay(1000);
    /*
    Sets up the autons and passes in the all the routes as a vector (similar to an array)
    Each autonomousRoute contains the team color, name, description, and the acutal path
    */
    autonSelector.setAutons(std::vector<autonomousRoute>{
        //autonomousRoute{"color", "name", "description", path from Autonomous_Paths.hpp},
        autonomousRoute{"red", "Red Auton 1", "1st Red Auton", redAuton1},
        autonomousRoute{"red", "Red Auton 2", "2nd Red Auton", redAuton2},
        autonomousRoute{"blue", "Blue Auton 1", "1st Blue Auton", blueAuton1},
        autonomousRoute{"blue", "Blue Auton 2", "2nd Blue Auton", blueAuton2}
    });
    autonSelector.setSkillsAuton(autonomousRoute{"red", "Skills", "Skills Auton", exampleAuton});
    // Starts the auton selector screen (NOT the actual auton yet)
    autonSelector.start();

    // ===================================================================
    // =========== Put standard initialization code below here ===========
    // ===================================================================
}

void disabled() {}
   
void competition_initialize() {}

void autonomous() {
    // Code to run during the autonomous period
    autonSelector.runAuton();
}

namespace {
// Press A to cycle through these driver-control choices.
enum class DriveMode {
    tank,
    singleStickArcade,
    splitStickArcade,
    singleStickCurvature,
    splitStickCurvature
};

const char* driveModeName(DriveMode mode) {
    switch (mode) {
        case DriveMode::tank: return "Tank";
        case DriveMode::singleStickArcade: return "1-stick Arc";
        case DriveMode::splitStickArcade: return "2-stick Arc";
        case DriveMode::singleStickCurvature: return "1-stick Curv";
        case DriveMode::splitStickCurvature: return "2-stick Curv";
    }
    return "Unknown";
}

DriveMode nextDriveMode(DriveMode mode) {
    constexpr int modeCount = 5;
    const int next = (static_cast<int>(mode) + 1) % modeCount;
    return static_cast<DriveMode>(next);
}

// These are example values. Tune them for your arm geometry and claw speed.
constexpr double lowGoalPosition = 150;
constexpr double middleGoalPosition = 350;
constexpr double topGoalPosition = 550;
constexpr int armMacroVelocity = 100;
constexpr int clawVelocity = 100;
constexpr int ballDetectionDistanceMm = 100;
constexpr std::uint32_t clawMoveTimeMs = 600;
constexpr std::uint32_t ballHoldTimeMs = 2000;

enum class ClawSequence {
    idle,
    waitingForBall,
    closing,
    holding,
    opening
};

std::atomic_bool clawTaskRunning{false};
std::atomic_bool cancelClawTask{false};

bool ballDetected() {
    const std::int32_t reading = distance.get_distance();
    return reading > 0 && reading <= ballDetectionDistanceMm;
}

// A task must check for cancellation regularly so manual control can take over.
bool interruptibleDelay(std::uint32_t durationMs) {
    constexpr std::uint32_t checkPeriodMs = 20;
    for (std::uint32_t elapsed = 0; elapsed < durationMs; elapsed += checkPeriodMs) {
        if (cancelClawTask.load()) return false;
        pros::delay(checkPeriodMs);
    }
    return true;
}

void runClawTaskMacro() {
    while (!cancelClawTask.load() && !ballDetected()) pros::delay(20);

    if (!cancelClawTask.load()) {
        claw.move_velocity(clawVelocity);
        if (interruptibleDelay(clawMoveTimeMs) && interruptibleDelay(ballHoldTimeMs)) {
            claw.move_velocity(-clawVelocity);
            interruptibleDelay(clawMoveTimeMs);
        }
    }

    claw.move_velocity(0);
    clawTaskRunning.store(false);
}
} // namespace
 

/* ================================== Improving Driver Control ==================================

- Controllers have 2 joysticks, each with an x (horizontal) and y (vertical) component
- Below we will go over some coding examples of different driver control options 

1) Option 1: Tank 
    - One simple way is to bind one joystick to one wheel and the other joystick to the second drivetrain.
    - Look at the following example to see how to implement it.

    chassis.tank(
        int left,                   -> Power for the left side (-127, 127)
        int right,                  -> Power for the right side (-127, 127)
        bool disableDriveCurve,     -> True = NO curve, Default = false
    )

2) Option 2: Single Stick Arcade 
    - One stick is used to control the robot completely  
    - Both the X and Y readings from the joystick are used
3) Option 3: Double Stick Arcade 
    - Similar to the single stick, but one stick controls the turning and one controls the drive
    - Usually, the left stick controls the drive and the right stick controls turning

    chassis.arcade(
        int throttle,               -> Power for the forward/backward movement (-127, 127)
        int turn,                   -> Power for the turning (-127, 127)
        bool disableDriveCurve,     -> True = NO curve, Default = false
        float desaturateBias        -> How much to favor angular motion over lateral motion (0-1)
                                        0 = favor lateral, 1 = favor angular, 0.5 = equal
    )
    - Why do we have desaturateBias?

4) Option 4: Single/Double Curvature
    - Similar to arcade but is better for turning
    - Turns the robot based on a curve rather than on the spot
    - Useful for high speed turning to be more controlled
    - More used in FRC style robots

    chassis.curvature(
        int throttle,               -> Power for the forward/backward movement (-127, 127)
        int turn,                   -> Power for the turning (-127, 127)
        bool disableDriveCurve      -> True = NO curve, Default = false
    )


Task:
    - Implement each type of drivetrain above
    - Pay special attention to the desaturateBias parameter for arcade
    - Now make a macro that can switch between the different types of controls
*/
void opcontrol() {
    arm.set_brake_mode(hold);
    claw.set_brake_mode(hold);
    arm.tare_position();

    DriveMode driveMode = DriveMode::tank;
    ClawSequence clawSequence = ClawSequence::idle;
    std::uint32_t clawSequenceStart = 0;
    bool wasManuallyMovingArm = false;
    master.print(0, 0, "%-14s", driveModeName(driveMode));

	while (true) {
		const int leftY = master.get_analog(ANALOG_LEFT_Y);
		const int leftX = master.get_analog(ANALOG_LEFT_X);
		const int rightY = master.get_analog(ANALOG_RIGHT_Y);
		const int rightX = master.get_analog(ANALOG_RIGHT_X);

        if (master.get_digital_new_press(buttons::A)) {
            driveMode = nextDriveMode(driveMode);
            master.print(0, 0, "%-14s", driveModeName(driveMode));
        }

        switch (driveMode) {
            case DriveMode::tank:
                chassis.tank(leftY, rightY);
                break;
            case DriveMode::singleStickArcade:
                chassis.arcade(leftY, leftX, false, 0.5);
                break;
            case DriveMode::splitStickArcade:
                // 0.3 favors forward motion when throttle + turn would exceed 127.
                chassis.arcade(leftY, rightX, false, 0.3);
                break;
            case DriveMode::singleStickCurvature:
                chassis.curvature(leftY, leftX);
                break;
            case DriveMode::splitStickCurvature:
                chassis.curvature(leftY, rightX);
                break;
        }

        // Manual arm control overrides a position macro.
        if (master.get_digital(buttons::L1)) {
            arm.move_velocity(armMacroVelocity);
            wasManuallyMovingArm = true;
        } else if (master.get_digital(buttons::L2)) {
            arm.move_velocity(-armMacroVelocity);
            wasManuallyMovingArm = true;
        } else if (master.get_digital_new_press(buttons::DOWN)) {
            arm.move_absolute(lowGoalPosition, armMacroVelocity);
            wasManuallyMovingArm = false;
        } else if (master.get_digital_new_press(buttons::RIGHT)) {
            arm.move_absolute(middleGoalPosition, armMacroVelocity);
            wasManuallyMovingArm = false;
        } else if (master.get_digital_new_press(buttons::UP)) {
            arm.move_absolute(topGoalPosition, armMacroVelocity);
            wasManuallyMovingArm = false;
        } else if (wasManuallyMovingArm) {
            // Stop once when a manual button is released. Repeatedly sending
            // move_velocity(0) would cancel an active move_absolute macro.
            arm.move_velocity(0);
            wasManuallyMovingArm = false;
        }

        const bool manualClaw = master.get_digital(buttons::R1) ||
                                master.get_digital(buttons::R2);
        if (manualClaw) {
            // Manual input has highest priority and cancels either macro style.
            cancelClawTask.store(true);
            clawSequence = ClawSequence::idle;
            claw.move_velocity(master.get_digital(buttons::R1) ? clawVelocity
                                                               : -clawVelocity);
        } else {
            // X demonstrates the macro without a task: the main loop advances a
            // state machine a little each pass, so drivetrain control never pauses.
            if (master.get_digital_new_press(buttons::X) && !clawTaskRunning.load()) {
                clawSequence = clawSequence == ClawSequence::idle
                    ? ClawSequence::waitingForBall
                    : ClawSequence::idle;
                if (clawSequence == ClawSequence::idle) claw.move_velocity(0);
            }

            // B runs the same idea in a separate PROS task.
            if (master.get_digital_new_press(buttons::B) &&
                !clawTaskRunning.exchange(true)) {
                clawSequence = ClawSequence::idle;
                cancelClawTask.store(false);
                pros::Task::create(runClawTaskMacro, TASK_PRIORITY_DEFAULT,
                                   TASK_STACK_DEPTH_DEFAULT, "claw macro");
            }

            if (!clawTaskRunning.load()) {
                const std::uint32_t now = pros::millis();
                switch (clawSequence) {
                    case ClawSequence::idle:
                        claw.move_velocity(0);
                        break;
                    case ClawSequence::waitingForBall:
                        if (ballDetected()) {
                            claw.move_velocity(clawVelocity);
                            clawSequence = ClawSequence::closing;
                            clawSequenceStart = now;
                        }
                        break;
                    case ClawSequence::closing:
                        if (now - clawSequenceStart >= clawMoveTimeMs) {
                            claw.move_velocity(0);
                            clawSequence = ClawSequence::holding;
                            clawSequenceStart = now;
                        }
                        break;
                    case ClawSequence::holding:
                        if (now - clawSequenceStart >= ballHoldTimeMs) {
                            claw.move_velocity(-clawVelocity);
                            clawSequence = ClawSequence::opening;
                            clawSequenceStart = now;
                        }
                        break;
                    case ClawSequence::opening:
                        if (now - clawSequenceStart >= clawMoveTimeMs) {
                            claw.move_velocity(0);
                            clawSequence = ClawSequence::idle;
                        }
                        break;
                }
            }
        }
		
        pros::delay(20);
	}
}

//================================= Macros =====================================================================
/*
- Macros are a simple way to run a set of commands with one button press
- They are useful for complex actions that would be difficult to do manually
    - Additionally, they ensure consistency and accuracy, especially in high-pressure situations
- However, unlike macros != auton
    - Auton code requires no driver input and generally requires a longer sequence of actions
    - Macros are generally short sequences of actions that require some driver input
- Think of some examples of macros in a VEX game


Practice:
    1. Macros for raising the arm for low, middle, and top goals
    2. Macro to have the claw automatically close when it senses a ball
    3. Now have the macro wait a couple of seconds and then automatically drop the ball. So all you have to do is align the robot!
    4. Try coding this macro both with and without a task. Which is more correct?

Controls implemented above:
    A               Cycle through all five drive modes
    L1 / L2         Raise / lower the arm manually
    D-pad Down      Move arm to the low goal position
    D-pad Right     Move arm to the middle goal position
    D-pad Up        Move arm to the top goal position
    R1 / R2         Close / open the claw manually (and cancel a claw macro)
    X               Auto-detect, grab, wait, and drop using a state machine
    B               Auto-detect, grab, wait, and drop using a PROS task

The state-machine version is usually the best default here: it stays responsive
without adding two tasks that can write to the same motor at the same time. A
task is useful when the concurrent action is more complex, but it needs explicit
cancellation and motor-ownership rules, as shown above.
*/
