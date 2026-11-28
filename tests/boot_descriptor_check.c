/*
Check a UAVCAN firmware update image the way the bootloader does (is_app_valid in
bootloader/src/main.c): find the APDesc00 descriptor on an 8-byte boundary, then run
crc64_add_word over image_size bytes as 32-bit words, with the image_crc field read as zero.
Prints the CRC and exits 0 if it matches the descriptor.
*/
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "crc.h"

int main(int argc, char **argv) {
    FILE *f;
    long size;
    uint8_t *image;
    size_t offset, i, words, crc_word;
    uint64_t crc, image_crc;
    uint32_t image_size, word;

    if (argc != 2) {
        fprintf(stderr, "usage: %s IMAGE\n", argv[0]);
        return 2;
    }
    f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 2;
    }
    fseek(f, 0, SEEK_END);
    size = ftell(f);
    fseek(f, 0, SEEK_SET);
    image = calloc((size_t)size + 8u, 1u);
    if (!image || fread(image, 1u, (size_t)size, f) != (size_t)size) {
        fprintf(stderr, "read failed\n");
        return 2;
    }
    fclose(f);

    for (offset = 0; offset + 32u <= (size_t)size; offset += 8u) {
        if (memcmp(image + offset, "APDesc00", 8u) == 0) {
            break;
        }
    }
    if (offset + 32u > (size_t)size) {
        fprintf(stderr, "no descriptor\n");
        return 1;
    }

    memcpy(&image_crc, image + offset + 8u, 8u);
    memcpy(&image_size, image + offset + 16u, 4u);
    if (image_size > (uint32_t)size || image_size % 4u) {
        fprintf(stderr, "bad image_size %u (file is %ld bytes)\n", image_size, size);
        return 1;
    }

    crc_word = (offset + 8u) / 4u;
    words = image_size / 4u;
    crc = CRC64_INITIAL;
    for (i = 0; i < words; i++) {
        if (i == crc_word || i == crc_word + 1u) {
            word = 0u;
        } else {
            memcpy(&word, image + 4u * i, 4u);
        }
        crc = crc64_add_word(crc, word);
    }
    crc ^= CRC64_OUTPUT_XOR;

    printf("%016llx %016llx\n", (unsigned long long)crc, (unsigned long long)image_crc);
    free(image);
    return crc == image_crc ? 0 : 1;
}
