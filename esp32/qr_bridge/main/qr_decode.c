#include "qr_decode.h"
#include <string.h>

/* Compare each pixel with its local mean. A rolling box sum keeps memory
 * bounded to one row even when the phone screen has a strong gradient. */
static void local_threshold(const uint8_t *gray, uint8_t *dst, int radius, int bias)
{
    int columns[QR_WIDTH] = {0};
    for (int y = 0; y < radius; ++y) {
        for (int x = 0; x < QR_WIDTH; ++x) columns[x] += gray[y * QR_WIDTH + x];
    }
    for (int y = 0; y < QR_HEIGHT; ++y) {
        int top = y - radius;
        int bottom = y + radius;
        for (int x = 0; x < QR_WIDTH; ++x) {
            if (top > 0) columns[x] -= gray[(top - 1) * QR_WIDTH + x];
            if (bottom < QR_HEIGHT) columns[x] += gray[bottom * QR_WIDTH + x];
        }
        int height = (bottom < QR_HEIGHT ? bottom + 1 : QR_HEIGHT) - (top > 0 ? top : 0);
        int sum = 0;
        for (int x = 0; x < radius; ++x) sum += columns[x];
        for (int x = 0; x < QR_WIDTH; ++x) {
            int left = x - radius;
            int right = x + radius;
            if (left > 0) sum -= columns[left - 1];
            if (right < QR_WIDTH) sum += columns[right];
            int width = (right < QR_WIDTH ? right + 1 : QR_WIDTH) - (left > 0 ? left : 0);
            int area = width * height;
            int i = y * QR_WIDTH + x;
            dst[i] = (gray[i] + bias) * area < sum + area / 2 ? 0 : 255;
        }
    }
}

bool qr_decode_frame(struct quirc *decoder, const uint8_t *gray, char task[TASK_LENGTH + 1])
{
    static struct quirc_code qr;
    static struct quirc_data payload;
    static const struct { int radius, bias; } passes[] = {{0, 0}, {5, 2}, {10, 6}};
    task[0] = 0;
    for (unsigned pass = 0; pass < sizeof passes / sizeof passes[0]; ++pass) {
        /* quirc_end reuses the image for its region labels. Always rebuild
         * the next pass from the original, still-owned camera buffer. */
        uint8_t *image = quirc_begin(decoder, NULL, NULL);
        if (pass == 0) memcpy(image, gray, QR_WIDTH * QR_HEIGHT);
        else local_threshold(gray, image, passes[pass].radius, passes[pass].bias);
        quirc_end(decoder);
        for (int i = 0; i < quirc_count(decoder); ++i) {
            quirc_extract(decoder, i, &qr);
            if (quirc_decode(&qr, &payload)) {
                quirc_flip(&qr);
                if (quirc_decode(&qr, &payload)) continue;
            }
            const char *text = (const char *)payload.payload;
            if (!task_parse(text, payload.payload_len, NULL)) continue;
            if (task[0] && memcmp(task, text, TASK_LENGTH)) {
                task[0] = 0;
                return false;
            }
            memcpy(task, text, TASK_LENGTH);
            task[TASK_LENGTH] = 0;
        }
        if (task[0]) return true;
    }
    return false;
}
