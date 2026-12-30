// The PY32F031's coprocessors: the CORDIC polled and by interrupt, its square
// root by both, and the divider. Fractions are reported in millionths.
#include "bench.h"

static CORDIC_HandleTypeDef cordic = {.Instance = CORDIC};
static CORDIC_ConfigTypeDef config;
static CORDIC_CalculatedTypeDef values;
static CORDIC_SQRT_CalculatedTypeDef root;
static volatile uint32_t calculated, overflowed, extracted;

void CORDIC_IRQHandler(void) {
    HAL_CORDIC_IRQHandler(&cordic, &config, &values);
}

void SQRT_IRQHandler(void) {
    HAL_CORDIC_SQRT_IRQHandler(&cordic, &root);
}

void HAL_CORDIC_CalculateCpltCallback(CORDIC_HandleTypeDef *of) {
    (void)of;
    calculated = 1;
}

void HAL_CORDIC_ErrorCallback(CORDIC_HandleTypeDef *of) {
    overflowed = HAL_CORDIC_GetError(of) == HAL_CORDIC_ERROR_ACEF;
}

void HAL_CORDIC_SQRT_CalculateCpltCallback(CORDIC_HandleTypeDef *of) {
    (void)of;
    extracted = 1;
}

static uint32_t millionths(int32_t q31) {
    EXPECT(q31 >= 0);
    return ((uint64_t)q31 * 1000000) >> 31;
}

static void divide(uint32_t sign, uint32_t dividend, uint32_t divisor) {
    HDIV_HandleTypeDef divider = {.Instance = HDIV};
    HDIV_CalculatedTypeDef division = {.Sign = sign, .Dividend = dividend, .Divisor = divisor};
    TRY(HAL_HDIV_Init(&divider));
    TRY(HAL_HDIV_Calculate(&divider, &division));
    if (sign == HDIV_MODE_SIGNED) {
        division.Quotient = -division.Quotient;
        division.Remainder = -division.Remainder;
    }
    report("quotient", division.Quotient);
    report("remainder", division.Remainder);
}

int main(void) {
    start();
    __HAL_RCC_CORDIC_CLK_ENABLE();
    __HAL_RCC_HDIV_CLK_ENABLE();
    HAL_NVIC_EnableIRQ(CORDIC_IRQn);
    HAL_NVIC_EnableIRQ(SQRT_IRQn);
    TRY(HAL_CORDIC_Init(&cordic));

    // 30 degrees.
    config.Function = CORDIC_FUNCTION_SIN_COS;
    config.InSize = CORDIC_INSIZE_32BITS;
    config.OutSize = CORDIC_OUTSIZE_32BITS;
    config.StartMode = CORDIC_STARTMODE_NOT_AUTO;
    config.Iterations = 24;
    values.Theta = 0x7FFFFFFF / 6;
    TRY(HAL_CORDIC_Configure(&cordic, &config));
    TRY(HAL_CORDIC_Calculate(&cordic, &config, &values, 10));
    report("sin", millionths(values.Sin));
    report("cos", millionths(values.Cos));

    config.Function = CORDIC_FUNCTION_ARCTAN_MOD;
    config.ArctanModInOutSize = CORDIC_ARCTAN_MOD_IN_OUT_SIZE_NOT_24BITS;
    config.StartMode = CORDIC_STARTMODE_AUTO;
    values.X = values.Y = 0x20000000;
    TRY(HAL_CORDIC_Configure(&cordic, &config));
    TRY(HAL_CORDIC_Calculate_IT(&cordic, &config, &values));
    AWAIT(calculated);
    report("arctan", millionths(values.Arctan));
    report("mod", millionths(values.Mod));
    values.X = values.Y = 0x7FFFFFFF;
    TRY(HAL_CORDIC_Calculate_IT(&cordic, &config, &values));
    AWAIT(overflowed);
    say("overflow\n");

    root.Rad = 1000000;
    TRY(HAL_CORDIC_SQRT_Calculate(&cordic, &root, 10));
    report("root", root.SqrtValue);
    root.Rad = 0xFFFFFFFF;
    TRY(HAL_CORDIC_SQRT_Calculate_IT(&cordic, &root));
    AWAIT(extracted);
    report("root", root.SqrtValue);

    divide(HDIV_MODE_SIGNED, -1000000, 997);
    divide(HDIV_MODE_UNSIGNED, 4000000000, 997);
    for (;;)
        ;
}
