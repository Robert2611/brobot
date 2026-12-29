#include "WebProtocol.h"
#include "Configuration.h"
#include <cstdio>
#include <cstring>

struct Setting
{
    const char *id;
    const char *label;
    float value;
    float min;
    float max;
    float step;
    // factor from the displayed to the internal unit
    float scale;
    void (Brobot::*set)(float);
};

static const int MAX_POINTS_PER_MESSAGE = 20;

static const float MAX_CUTOFF = MAX_CUTTOFF_RATIO * 100;

static Setting settings[] = {
    {"v_kp", "Geschwindigkeit Kp", DEFAULT_VELOCITY_KP, 0, 100, 1, 1, &Brobot::setVelocityKp},
    {"v_ki", "Geschwindigkeit Ki", DEFAULT_VELOCITY_KI, 0, 100, 1, 1, &Brobot::setVelocityKi},
    {"v_kd", "Geschwindigkeit Kd", DEFAULT_VELOCITY_KD, 0, 100, 1, 1, &Brobot::setVelocityKd},
    {"v_imax", "Geschwindigkeit max. Integral", DEFAULT_VELOCITY_I_MAX, 0, 100, 1, 1, &Brobot::setVelocityImax},
    {"a_set", "Winkel Sollwert [°]", DEFAULT_ANGLE_SETPOINT, -5, 5, 0.1, PI / 180, &Brobot::setAngleSetpoint},
    {"a_kp", "Winkel Kp", DEFAULT_ANGLE_KP, 0, 200, 1, 1, &Brobot::setAngleKp},
    {"a_ki", "Winkel Ki", DEFAULT_ANGLE_KI, 0, 100, 1, 1, &Brobot::setAngleKi},
    {"a_kd", "Winkel Kd", DEFAULT_ANGLE_KD, 0, 100, 1, 1, &Brobot::setAngleKd},
    {"a_imax", "Winkel max. Integral", DEFAULT_ANGLE_I_MAX, 0, 100, 1, 1, &Brobot::setAngleImax},
    {"a_f", "Winkel Kd Grenzfrequenz [Hz]", DEFAULT_CUTTOFF_FREQUENCY, 10, MAX_CUTOFF, 1, 1, &Brobot::setCutOffFrequency},
    {"wheels", "Radabstand [cm] (größer: dreht weiter)", WHEEL_DISTANCE_CM, 9, 14, 0.1, 1, &Brobot::setWheelDistance},
};

void WebProtocol::begin(Brobot *brobot, DriveControl *driveControl)
{
    this->brobot = brobot;
    this->driveControl = driveControl;
}

std::string WebProtocol::handleMessage(const char *message)
{
    float a, b;
    char id[16];
    DriveProgram &program = driveControl->program;
    program.keepAlive();
    if (message[0] == 'w')
        return addPathPoints(message);
    if (strcmp(message, "p stop") == 0)
        program.cancel();
    else if (sscanf(message, "p line %f", &a) == 1)
        program.startLine(a);
    else if (sscanf(message, "p turn %f", &a) == 1)
        program.startTurn(a);
    else if (sscanf(message, "p square %f", &a) == 1)
        program.startSquare(a);
    else if (sscanf(message, "p triangle %f", &a) == 1)
        program.startTriangle(a);
    else if (sscanf(message, "p return %f", &a) == 1)
        program.startReturn(a);
    else if (strcmp(message, "p dance") == 0)
        program.startDance();
    else if (sscanf(message, "p path %f", &a) == 1)
        program.startPath(a);
    if (message[0] == '?' || message[0] == 'p')
        return status();
    if (sscanf(message, "d %f %f", &a, &b) == 2)
        driveControl->command(DriveSource::Phone, a, b);
    else if (sscanf(message, "m %f", &a) == 1)
        driveControl->testMotors(a);
    else if (strcmp(message, "r") == 0)
        brobot->recorder.start(describeSettings());
    else if (sscanf(message, "s %15s %f", id, &a) == 2)
        changeSetting(id, a);
    return "";
}

std::string WebProtocol::addPathPoints(const char *message)
{
    PathPoint points[MAX_POINTS_PER_MESSAGE];
    int index = 0, count = 0, length = 0;
    if (sscanf(message, "w %d%n", &index, &length) != 1)
        return "";
    const char *position = message + length;
    while (count < MAX_POINTS_PER_MESSAGE
           && sscanf(position, "%f %f%n", &points[count].forward, &points[count].right, &length) == 2)
    {
        position += length;
        count++;
    }
    char answer[16];
    snprintf(answer, sizeof(answer), "w %d", driveControl->program.addPathPoints(index, points, count));
    return answer;
}

std::string WebProtocol::status() const
{
    char text[140];
    snprintf(text, sizeof(text), "!%d %.1f %.1f %d %.2f %lu %d %d %.2f %.0f %d %d %.2f", (int)driveControl->program.getState(),
             brobot->getAngle() * 180 / PI, brobot->getTiltError() * 180 / PI, (int)brobot->isBalancing(), brobot->getVelocity(),
             (unsigned long)brobot->getSampleCount(), brobot->getStopCount(), (int)brobot->getStopReason(), brobot->getRateRatio(),
             brobot->getAngleDelay() * 1000, (int)brobot->recorder.getState(), brobot->recorder.getCount(), driveControl->program.getPathProgress());
    return text;
}

std::string WebProtocol::describeSettings() const
{
    std::string text;
    for (const Setting &setting : settings)
    {
        char entry[40];
        snprintf(entry, sizeof(entry), "%s%s=%.2f", text.empty() ? "" : " ", setting.id, setting.value);
        text += entry;
    }
    return text;
}

void WebProtocol::changeSetting(const char *id, float value)
{
    if (!std::isfinite(value))
        return;
    for (Setting &setting : settings)
    {
        if (strcmp(setting.id, id) != 0)
            continue;
        setting.value = constrain(value, setting.min, setting.max);
        (brobot->*setting.set)(setting.value * setting.scale);
    }
}

std::string WebProtocol::settingsJson() const
{
    std::string json = "[";
    for (const Setting &setting : settings)
    {
        char entry[200];
        snprintf(entry, sizeof(entry),
                 "{\"id\":\"%s\",\"label\":\"%s\",\"value\":%.2f,\"min\":%.2f,\"max\":%.2f,\"step\":%.2f}",
                 setting.id, setting.label, setting.value, setting.min, setting.max, setting.step);
        if (json.size() > 1)
            json += ",";
        json += entry;
    }
    return json + "]";
}
