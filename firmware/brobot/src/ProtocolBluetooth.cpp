#include "ProtocolBluetooth.h"

ProtocolBluetooth::ProtocolBluetooth() : Protocol()
{
    msg_ptr = msg;
}

void ProtocolBluetooth::begin()
{
    stream = new BluetoothSerial();
    stream->begin(DeviceName);
}

void ProtocolBluetooth::addCommand(String _name, CommandHandler_t _handler)
{
    Command_t *cmd = new Command_t();
    cmd->name = _name;
    cmd->handler = _handler;
    if (first_command == 0)
    {
        first_command = cmd;
    }
    else
    {
        Command_t *cmd = first_command;
        while (cmd->next != 0)
        {
            cmd = cmd->next;
        }
        cmd->next = cmd;
    }
}

void ProtocolBluetooth::update()
{
    //handle incomming characters
    while (stream->available())
    {
        char c = stream->read();
        stream->print("Recieved: ");
        stream->println(c);
        switch (c)
        {
        case '\r':
            // terminate the msg and reset the msg ptr. then send
            // it to the handler for processing.
            *msg_ptr = '\0';
            process();
            msg_ptr = msg;
            break;

        case '\n':
            // ignore newline characters. they usually come in pairs
            // with the \r characters we use for newline detection.
            break;

        case '\b':
            // backspace
            if (msg_ptr > msg)
            {
                msg_ptr--;
            }
            break;

        default:
            // normal character entered. add it to the buffer
            *msg_ptr++ = c;
            break;
        }
    }
}

void ProtocolBluetooth::process()
{
    char *input = (char *)msg;
    uint8_t param_c = 0;
    char *param_v[30];
    char *command;

    //fflush(stdout);

    command = strtok(input, " ");
    if (command == NULL)
        return;
    bool stop = false;
    do
    {
        param_v[param_c] = strtok(NULL, " ");
        if (param_v[param_c] != NULL)
        {
            param_c++;
        }
        else
        {
            stop = true;
        }
    } while ((param_c < 30) && !stop);
    onCommand(command, param_c, param_v);
}

void ProtocolBluetooth::onCommand(const char *command, int param_c, char **param_v)
{
    Command_t *cmd = first_command;
    //find command with the right name
    while (cmd != 0)
    {
        if (!strcmp(command, cmd->name.c_str()) && param_c >= 1)
        {
            String parameter(param_v[0]);
            cmd->handler(parameter);
            return;
        }
        cmd = cmd->next;
    }
    stream->print("Unknown command \"");
    stream->print(command);
    stream->println("\"");
}

void ProtocolBluetooth::print(String s)
{
    stream->print(s);
}