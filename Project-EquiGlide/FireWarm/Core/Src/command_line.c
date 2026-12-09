#include "command_line.h"

static char line[COMMAND_LINE_SIZE];
static unsigned int length;
static bool discard;

void CommandLine_Reset(void)
{
    length = 0U;
    discard = false;
    line[0] = '\0';
}

bool CommandLine_Feed(uint8_t byte)
{
    if (byte == '\r' || byte == '\n')
    {
        const bool complete = !discard && length > 0U;
        if (complete)
        {
            line[length] = '\0';
        }
        length = 0U;
        discard = false;
        return complete;
    }
    if (discard)
    {
        return false;
    }
    if (length >= COMMAND_LINE_MAX || byte < ' ' || byte > '~')
    {
        discard = true;
        line[0] = '\0';
        return false;
    }
    line[length++] = (char)byte;
    line[length] = '\0';
    return false;
}

const char *CommandLine_Text(void)
{
    return line;
}