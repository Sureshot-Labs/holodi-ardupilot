/* A program that only references the eight routines: run.sh links it with
 * the replacement objects ahead of -lm and reads the map to see which newlib
 * objects the image still contains. Never run. */
#include <math.h>

static float (*const volatile unary[])(float) = {sinf, cosf, tanf, asinf, acosf, atanf};
static float (*const volatile binary[])(float, float) = {atan2f, fmodf};

int main(void)
{
    float sum = 0.0f;
    for (unsigned i = 0; i < sizeof unary / sizeof unary[0]; i++) {
        sum += unary[i](0.5f);
    }
    for (unsigned i = 0; i < sizeof binary / sizeof binary[0]; i++) {
        sum += binary[i](0.5f, 2.0f);
    }
    return (int)sum;
}
