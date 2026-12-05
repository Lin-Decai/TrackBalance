#include "telemetry_format.h"
#include <math.h>
#include <stdarg.h>
#include <stdint.h>

typedef struct {
    char *buffer;
    size_t size;
    size_t length;
} Output;

static void put(Output *out, char c)
{
    if (out->size != 0U && out->length < out->size - 1U) {
        out->buffer[out->length] = c;
    }
    ++out->length;
}

static void put_text(Output *out, const char *text)
{
    while (*text != '\0') {
        put(out, *text++);
    }
}

static void put_uint(Output *out, unsigned long value, unsigned base, unsigned width)
{
    char digits[sizeof(value) * 3U];
    unsigned n = 0U;

    do {
        unsigned digit = (unsigned)(value % base);
        digits[n++] = "0123456789ABCDEF"[digit];
        value /= base;
    } while (value != 0UL);
    for (; width > n; --width) {
        put(out, '0');
    }
    while (n != 0U) {
        put(out, digits[--n]);
    }
}

static uint32_t round_even(double value)
{
    uint32_t whole = (uint32_t)value;
    double remainder = value - (double)whole;
    return whole + (remainder > 0.5 || (remainder == 0.5 && (whole & 1U) != 0U));
}

static void put_real(Output *out, double value, unsigned precision, char style)
{
    unsigned int scale = 1U;
    int exponent = 0;
    int scientific = 0;

    if (signbit(value)) {
        put(out, '-');
        value = -value;
    }
    if (!isfinite(value)) {
        put_text(out, isnan(value) ? "nan" : "inf");
        return;
    }
    /* Beyond the integer range, a scientific field still carries the magnitude. */
    if (style == 'g' || value >= (double)UINT32_MAX) {
        while (value >= 10.0) {
            value /= 10.0;
            ++exponent;
        }
        while (value != 0.0 && value < 1.0) {
            value *= 10.0;
            --exponent;
        }
        if (style == 'g') {
            for (unsigned i = 1U; i < precision; ++i) {
                scale *= 10U;
            }
            value = (double)round_even(value * scale) / scale;
            if (value >= 10.0) {
                value = 1.0;
                ++exponent;
            }
            scientific = exponent < -4 || exponent >= (int)precision;
            precision = (unsigned)((int)precision - 1 - (scientific ? 0 : exponent));
            if (!scientific) {
                for (int i = exponent; i > 0; --i) {
                    value *= 10.0;
                }
                for (int i = exponent; i < 0; ++i) {
                    value /= 10.0;
                }
            }
        } else {
            scientific = 1;
        }
    }

    uint32_t whole = (uint32_t)value;
    scale = 1U;
    for (unsigned i = 0U; i < precision; ++i) {
        scale *= 10U;
    }
    double fraction = (value - (double)whole) * scale;
    uint32_t decimal = precision != 0U ? round_even(fraction) : round_even(value) - whole;
    if (decimal == scale) {
        decimal = 0U;
        ++whole;
    }
    if (scientific && whole == 10U) {
        whole = 1U;
        ++exponent;
    }
    if (style == 'g') {
        while (precision != 0U && decimal % 10U == 0U) {
            decimal /= 10U;
            --precision;
        }
    }
    put_uint(out, whole, 10U, 0U);
    if (precision != 0U) {
        put(out, '.');
        put_uint(out, decimal, 10U, precision);
    }
    if (scientific) {
        put(out, 'e');
        put(out, exponent < 0 ? '-' : '+');
        put_uint(out, (unsigned)(exponent < 0 ? -exponent : exponent), 10U, 2U);
    }
}

int Telemetry_Format(char *buffer, size_t size, const char *format, ...)
{
    Output out = {buffer, size, 0U};
    va_list args;
    va_start(args, format);
    while (*format != '\0') {
        if (*format != '%') {
            put(&out, *format++);
            continue;
        }
        ++format;
        unsigned width = 0U;
        unsigned precision = 6U;
        if (*format == '0' && (format[1] == '2' || format[1] == '8')) {
            width = (unsigned)(format[1] - '0');
            format += 2;
        }
        if (*format == '.' && format[1] >= '0' && format[1] <= '6') {
            ++format;
            precision = (unsigned)(*format++ - '0');
        }
        int is_long = (*format == 'l');
        format += is_long;
        char conversion = *format++;
        switch (conversion) {
        case 's':
            put_text(&out, va_arg(args, const char *));
            break;
        case 'd': {
            long value = is_long ? va_arg(args, long) : va_arg(args, int);
            if (value < 0) {
                put(&out, '-');
            }
            put_uint(&out, value < 0 ? 0UL - (unsigned long)value : (unsigned long)value, 10U, width);
            break;
        }
        case 'u':
        case 'X':
            put_uint(&out, is_long ? va_arg(args, unsigned long) : va_arg(args, unsigned),
                     conversion == 'X' ? 16U : 10U, width);
            break;
        case 'f':
        case 'g':
            if (conversion == 'g' && precision == 0U) {
                precision = 1U;
            }
            put_real(&out, va_arg(args, double), precision, conversion);
            break;
        case '%':
            put(&out, '%');
            break;
        default:
            va_end(args);
            if (size != 0U) {
                buffer[0] = '\0';
            }
            return -1;
        }
    }
    va_end(args);
    if (size != 0U) {
        buffer[out.length < size ? out.length : size - 1U] = '\0';
    }
    return (int)out.length;
}
