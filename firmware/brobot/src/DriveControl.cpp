#include "DriveControl.h"

void DriveControl::begin(Brobot *brobot)
{
    this->brobot = brobot;
}

void DriveControl::command(DriveSource source, float forward, float right)
{
    if (!std::isfinite(forward) || !std::isfinite(right))
        return;
    Command &command = commands[(int)source];
    command.forward = constrain(forward, -1, 1);
    command.right = constrain(right, -1, 1);
    command.receivedMillis = millis();
    command.valid = true;
}

void DriveControl::testMotors(float speed)
{
    if (!std::isfinite(speed))
        return;
    testMillis = millis();
    testSpeed = constrain(speed, -MAX_VELOCITY, MAX_VELOCITY);
}

void DriveControl::update(float yaw)
{
    // read this first, see below
    uint32_t testReceived = testMillis;
    if ((uint32_t)millis() - testReceived > COMMAND_TIMEOUT_MILLIS)
        testSpeed = 0;
    brobot->setTestSpeed(testSpeed);

    float forward = 0;
    float right = 0;
    for (Command &command : commands)
    {
        // read this first, a command can arrive at any time in another task
        uint32_t received = command.receivedMillis;
        if (command.valid && (uint32_t)millis() - received > COMMAND_TIMEOUT_MILLIS)
            command.valid = false;
        if (command.valid && (command.forward != 0 || command.right != 0))
        {
            forward = command.forward;
            right = command.right;
            program.cancel();
            break;
        }
    }
    program.update(brobot->getTimeStep(), brobot->getDistance(), yaw, brobot->isBalancing());
    // only one of them is different from zero
    brobot->setVelocitySetpoint(forward * MAX_VELOCITY_SETPOINT + program.getVelocity());
    brobot->setTurnSpeed(right * MAX_TURN_SPEED + program.getTurnSpeed());
}
