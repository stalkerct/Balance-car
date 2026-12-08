/*
 * 串口文本命令的基础解析与直立 PD 命令。
 * EEPROM 写入和运行中保护由应用层处理。
 */

#ifndef CART_PD_COMMAND_H
#define CART_PD_COMMAND_H

#include <stdio.h>

#define PD_KP_MAX_HUNDREDTHS 2000U
#define PD_KD_MAX_HUNDREDTHS  200U
#define PD_COMMAND_SET_REQUEST (-2)

/* 空格和制表符可分隔命令参数。 */
static int pd_command_is_space(char ch)
{
    return ch == ' ' || ch == '\t';
}

/* 跳过参数前后的空白。 */
static const char *pd_command_skip_space(const char *text)
{
    while (pd_command_is_space(*text)) {
        ++text;
    }
    return text;
}

/* Return the remainder after a case-insensitive match against an uppercase token. */
/* 不区分 ASCII 大小写匹配命令词，返回剩余文本。 */
static const char *pd_command_match(const char *text, const char *token)
{
    while (*token != '\0') {
        char ch = *text++;
        if (ch >= 'a' && ch <= 'z') {
            ch = (char)(ch - 'a' + 'A');
        }
        if (ch != *token++) {
            return NULL;
        }
    }
    return text;
}

/* 确认整条剩余文本只含指定命令及尾部空白。 */
static int pd_command_is(const char *text, const char *token)
{
    const char *rest = pd_command_match(text, token);

    return rest != NULL && *pd_command_skip_space(rest) == '\0';
}

/* 检测 ASCII 十进制数字。 */
static int pd_command_is_digit(char ch)
{
    return ch >= '0' && ch <= '9';
}

/* Read an unsigned decimal in hundredths, with up to two fractional digits. */
/* 读取最多两位小数的非负数，返回放大 100 倍的整数。 */
static const char *pd_command_read_hundredths(const char *text, unsigned max_whole,
                                              unsigned *value)
{
    unsigned whole = 0U;
    unsigned fraction = 0U;

    if (!pd_command_is_digit(*text)) {
        return NULL;
    }
    do {
        /* Once out of range, consume the rest without risking overflow. */
        if (whole <= max_whole) {
            whole = whole * 10U + (unsigned)(*text - '0');
        }
        ++text;
    } while (pd_command_is_digit(*text));

    if (*text == '.') {
        ++text;
        if (!pd_command_is_digit(*text)) {
            return NULL;
        }
        fraction = (unsigned)(*text++ - '0') * 10U;
        if (pd_command_is_digit(*text)) {
            fraction += (unsigned)(*text++ - '0');
        }
    }
    *value = whole * 100U + fraction;
    return text;
}

/* Return a reply length, or PD_COMMAND_SET_REQUEST with validated gains. */
/* 处理帮助及 PD 查询，返回保存请求时由上层安排写入。 */
static int cart_pd_command_reply(const char *command, float kp, float kd,
                                 unsigned *new_kp, unsigned *new_kd,
                                 char *reply, unsigned reply_size)
{
    const char *line = pd_command_skip_space(command);
    const char *rest;

    if (pd_command_is(line, "SPP")) {
        return snprintf(reply, reply_size, "SPPOK\r\n");
    }
    if (pd_command_is(line, "HELP")) {
        return snprintf(reply, reply_size,
                        "SPP PD1GET PD1SET kp=# kd=# PD1LIMIT GETLOG SETLOG BT|UART ON|OFF\r\n"
                        "SPD1GET SPD1SET kp=# ki=# [kf=#] SPD1ON SPD1OFF\r\n"
                        "POS1GET POS1ON POS1OFF PD1TRIM PD1DEAD\r\n"
                        "YAW1GET YAW1ON YAW1OFF\r\n");
    }
    if (pd_command_is(line, "PD1GET")) {
        return snprintf(reply, reply_size, "PD1 kp=%.2f kd=%.2f\r\n", kp, kd);
    }

    rest = pd_command_match(line, "PD1SET");
    if (rest == NULL) {
        return snprintf(reply, reply_size, "ERR command\r\n");
    }
    if (!pd_command_is_space(*rest)) {
        return snprintf(reply, reply_size, "ERR syntax\r\n");
    }
    rest = pd_command_match(pd_command_skip_space(rest), "KP=");
    if (rest != NULL) {
        rest = pd_command_read_hundredths(rest, PD_KP_MAX_HUNDREDTHS / 100U, new_kp);
    }
    if (rest == NULL || !pd_command_is_space(*rest)) {
        return snprintf(reply, reply_size, "ERR syntax\r\n");
    }
    rest = pd_command_match(pd_command_skip_space(rest), "KD=");
    if (rest != NULL) {
        rest = pd_command_read_hundredths(rest, PD_KD_MAX_HUNDREDTHS / 100U, new_kd);
    }
    if (rest == NULL || *pd_command_skip_space(rest) != '\0') {
        return snprintf(reply, reply_size, "ERR syntax\r\n");
    }
    if (*new_kp > PD_KP_MAX_HUNDREDTHS || *new_kd > PD_KD_MAX_HUNDREDTHS) {
        return snprintf(reply, reply_size, "ERR range kp=0..20 kd=0..2\r\n");
    }
    return PD_COMMAND_SET_REQUEST;
}

#endif

