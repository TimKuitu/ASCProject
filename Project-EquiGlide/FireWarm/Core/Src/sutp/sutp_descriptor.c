#include "sutp/sutp_descriptor.h"

#include "sutp/sutp_crc.h"

#include <string.h>

bool Sutp_Descriptor_Init(SutpDescriptor *descriptor, const char *text)
{
    if (descriptor == NULL || text == NULL)
    {
        return false;
    }
    const size_t length = strlen(text);
    if (length == 0U || length > SUTP_MAX_DESC)
    {
        return false;
    }
    const uint16_t chunks = (uint16_t)((length + SUTP_DESC_CHUNK - 1U) / SUTP_DESC_CHUNK);
    if (chunks == 0U || chunks > SUTP_MAX_CHUNKS)
    {
        return false;
    }
    descriptor->text = text;
    descriptor->length = (uint16_t)length;
    descriptor->chunk_count = chunks;
    descriptor->crc32 = Sutp_Crc32((const uint8_t *)text, length);
    return true;
}

size_t Sutp_Descriptor_Chunk(const SutpDescriptor *descriptor, uint16_t index,
                             size_t *offset, size_t *length)
{
    if (descriptor == NULL || index >= descriptor->chunk_count)
    {
        return 0U;
    }
    const size_t start = (size_t)index * SUTP_DESC_CHUNK;
    const size_t remaining = (size_t)descriptor->length - start;
    const size_t take = (remaining < SUTP_DESC_CHUNK) ? remaining : SUTP_DESC_CHUNK;
    if (offset != NULL)
    {
        *offset = start;
    }
    if (length != NULL)
    {
        *length = take;
    }
    return take;
}