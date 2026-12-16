/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief 两代协议共用的 TSV 读取、位模式比较和诊断检查。
 */

#ifndef ODRIVE_CAN_TEST_PROTOCOL_VECTORS_H
#define ODRIVE_CAN_TEST_PROTOCOL_VECTORS_H

#include <odrive_can_driver/frame.h>

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/** 单条协议测试向量。 */
typedef struct {
    size_t line;                  /**< 测试向量文件中的行号。 */
    char mode[32];                /**< 用例执行模式。 */
    uint32_t node;                /**< 传给编解码器的节点号。 */
    odrive_can_frame_view_t frame; /**< 接收输入帧或预期编码帧。 */
    uint8_t data[8];               /**< 帧数据缓冲区。 */
    char tag[32];                 /**< 消息名或预期错误名。 */
    uint32_t fields[5];           /**< 消息字段的原始位模式或预期错误详情。 */
    size_t field_count;           /**< 字段数量。 */
} vector_t;

/** 第一个断言失败时退出，Release 构建中也执行断言。 */
#define CHECK(vector, condition)                                                              \
    do {                                                                                      \
        if (!(condition)) {                                                                   \
            fprintf(stderr, "protocol vector line %zu: %s\n", (vector)->line, #condition);    \
            exit(EXIT_FAILURE);                                                               \
        }                                                                                     \
    } while (false)

/** 解析测试向量中的无符号值，拒绝超出 uint32_t 范围的输入。 */
static uint32_t unsigned_number(const vector_t *vector, const char *text, int base)
{
    char *end;
    CHECK(vector, text[0] != '-');
    if (base == 0) {
        base = strncmp(text, "0x", 2) == 0 ? 16 : 10;
    }
    errno = 0;
    uintmax_t value = strtoumax(text, &end, base);
    CHECK(vector, errno == 0 && end != text && *end == '\0' && value <= UINT32_MAX);
    return (uint32_t)value;
}

/** 解析消息字段，有符号负整数转换成相应的 32 位位模式。 */
static uint32_t field_bits(const vector_t *vector, const char *text)
{
    if (text[0] != '-') {
        return unsigned_number(vector, text, 0);
    }
    char *end;
    errno = 0;
    intmax_t value = strtoimax(text, &end, 10);
    CHECK(vector, errno == 0 && end != text && *end == '\0' && value >= INT32_MIN);
    return (uint32_t)value;
}

/** 分别解析测试模式、帧字段、线上有效载荷和预期结果。 */
static void read_vector(vector_t *vector, const char *line)
{
    char node[16];
    char id[16];
    char kind[16];
    char dlc[8];
    char data[17];
    char fields[64];
    char extra;
    int columns = sscanf(line, "%31s %15s %15s %15s %7s %16s %31s %63s %c",
                         vector->mode, node, id, kind, dlc, data, vector->tag, fields, &extra);
    CHECK(vector, columns == 8);
    vector->node = unsigned_number(vector, node, 0);

    if (strcmp(fields, "-") != 0) {
        char *field = fields;
        while (true) {
            char *next_field = strchr(field, ',');
            if (next_field != NULL) {
                *next_field = '\0';
            }
            CHECK(vector, vector->field_count < sizeof(vector->fields) / sizeof(vector->fields[0]));
            vector->fields[vector->field_count++] = field_bits(vector, field);
            if (next_field == NULL) {
                break;
            }
            field = next_field + 1;
        }
    }
    if (strncmp(vector->mode, "reject_", 7) == 0) {
        CHECK(vector, strcmp(id, "-") == 0 && strcmp(kind, "-") == 0);
        CHECK(vector, strcmp(dlc, "-") == 0 && strcmp(data, "-") == 0);
        return;
    }

    vector->frame.id_kind = ODRIVE_CAN_ID_STANDARD;
    if (strcmp(kind, "data") == 0 || strcmp(kind, "extended_data") == 0) {
        vector->frame.kind = ODRIVE_CAN_FRAME_DATA;
    } else if (strcmp(kind, "rtr") == 0) {
        vector->frame.kind = ODRIVE_CAN_FRAME_REMOTE;
    } else {
        CHECK(vector, strcmp(kind, "fd") == 0 || strcmp(kind, "extended_fd") == 0);
        vector->frame.kind = ODRIVE_CAN_FRAME_FD;
    }
    if (strcmp(kind, "extended_data") == 0 || strcmp(kind, "extended_fd") == 0) {
        vector->frame.id_kind = ODRIVE_CAN_ID_EXTENDED;
    }
    vector->frame.id = unsigned_number(vector, id, 0);
    CHECK(vector, vector->frame.id_kind == ODRIVE_CAN_ID_EXTENDED || vector->frame.id <= UINT16_MAX);
    uint32_t raw_dlc = unsigned_number(vector, dlc, 0);
    CHECK(vector, raw_dlc <= UINT8_MAX);
    vector->frame.dlc = (uint8_t)raw_dlc;

    if (strcmp(data, "-") != 0) {
        size_t hex_digits = strlen(data);
        CHECK(vector, hex_digits % 2 == 0 && strspn(data, "0123456789abcdefABCDEF") == hex_digits);
        vector->frame.data_len = hex_digits / 2;
        CHECK(vector, vector->frame.data_len <= sizeof(vector->data));
        for (size_t i = 0; i < vector->frame.data_len; ++i) {
            const char byte[] = {data[2 * i], data[2 * i + 1], '\0'};
            vector->data[i] = (uint8_t)unsigned_number(vector, byte, 16);
        }
        vector->frame.data = vector->data;
    }
    if (vector->frame.kind == ODRIVE_CAN_FRAME_DATA) {
        CHECK(vector, vector->frame.data_len == vector->frame.dlc);
    } else if (vector->frame.kind == ODRIVE_CAN_FRAME_REMOTE) {
        CHECK(vector, vector->frame.data_len == 0);
    }
}

/** 按对象字节写入或比较标量字段，保留完整的 binary32 位模式。 */
static void scalar_field(const vector_t *vector, void *member, size_t size, size_t index, bool build)
{
    uint32_t value = vector->fields[index];
    if (size == 1) {
        CHECK(vector, value <= UINT8_MAX);
        if (build) {
            *(uint8_t *)member = (uint8_t)value;
        } else {
            CHECK(vector, *(const uint8_t *)member == value);
        }
        return;
    }
    if (size == sizeof(uint16_t)) {
        CHECK(vector, value <= INT16_MAX || value >= UINT32_MAX - INT16_MAX);
    }
    uint16_t short_value = (uint16_t)value;
    const void *expected = size == sizeof(short_value) ? (const void *)&short_value : &value;
    CHECK(vector, size == sizeof(short_value) || size == sizeof(value));
    if (build) {
        memcpy(member, expected, size);
    } else {
        CHECK(vector, memcmp(member, expected, size) == 0);
    }
}

/** 查找预期的解码结果状态。成功解码消息的向量使用 OK。 */
static odrive_can_codec_status_t expected_decode_status(const char *tag)
{
    static const struct {
        const char *tag;
        odrive_can_codec_status_t status;
    } errors[] = {
        {"unrelated", ODRIVE_CAN_CODEC_UNRELATED},
        {"invalid_standard_id", ODRIVE_CAN_CODEC_INVALID_STANDARD_ID},
        {"unsupported_extended_id", ODRIVE_CAN_CODEC_UNSUPPORTED_EXTENDED_ID},
        {"unsupported_can_fd", ODRIVE_CAN_CODEC_UNSUPPORTED_CAN_FD},
        {"unsupported_command", ODRIVE_CAN_CODEC_UNSUPPORTED_COMMAND},
        {"invalid_frame_kind", ODRIVE_CAN_CODEC_INVALID_FRAME_KIND},
        {"invalid_length", ODRIVE_CAN_CODEC_INVALID_LENGTH},
        {"invalid_remote_dlc", ODRIVE_CAN_CODEC_INVALID_REMOTE_DLC},
        {"invalid_node_id", ODRIVE_CAN_CODEC_INVALID_NODE_ID},
    };
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        if (strcmp(tag, errors[i].tag) == 0) {
            return errors[i].status;
        }
    }
    return ODRIVE_CAN_CODEC_OK;
}

/** 检查被拒绝输入的错误详情，包含超出协议范围的原始数值。 */
static void check_decode_error(const vector_t *vector, odrive_can_codec_status_t status,
                               const odrive_can_codec_error_t *error)
{
    switch (status) {
    case ODRIVE_CAN_CODEC_INVALID_STANDARD_ID:
    case ODRIVE_CAN_CODEC_INVALID_REMOTE_DLC:
    case ODRIVE_CAN_CODEC_INVALID_NODE_ID:
        CHECK(vector, vector->field_count == 1);
        CHECK(vector, error->value == vector->fields[0]);
        break;
    case ODRIVE_CAN_CODEC_UNSUPPORTED_COMMAND:
    case ODRIVE_CAN_CODEC_INVALID_FRAME_KIND:
        CHECK(vector, vector->field_count == 1);
        CHECK(vector, error->command_id == vector->fields[0]);
        break;
    case ODRIVE_CAN_CODEC_INVALID_LENGTH:
        CHECK(vector, vector->field_count == 3);
        CHECK(vector, error->command_id == vector->fields[0]);
        CHECK(vector, error->expected_length == vector->fields[1]);
        CHECK(vector, error->actual_length == vector->fields[2]);
        break;
    default:
        CHECK(vector, vector->field_count == 0);
        break;
    }
}

/** 按测试模式查找编码应报错的浮点字段。 */
static odrive_can_float_field_t expected_non_finite_field(const vector_t *vector)
{
    static const struct {
        const char *mode;
        odrive_can_float_field_t field;
    } fields[] = {
        {"reject_position", ODRIVE_CAN_FLOAT_FIELD_POSITION},
        {"reject_velocity", ODRIVE_CAN_FLOAT_FIELD_VELOCITY},
        {"reject_torque_ff", ODRIVE_CAN_FLOAT_FIELD_TORQUE_FF},
        {"reject_torque", ODRIVE_CAN_FLOAT_FIELD_TORQUE},
        {"reject_acceleration", ODRIVE_CAN_FLOAT_FIELD_ACCELERATION},
        {"reject_deceleration", ODRIVE_CAN_FLOAT_FIELD_DECELERATION},
        {"reject_inertia", ODRIVE_CAN_FLOAT_FIELD_INERTIA},
        {"reject_current", ODRIVE_CAN_FLOAT_FIELD_CURRENT},
        {"reject_gain", ODRIVE_CAN_FLOAT_FIELD_GAIN},
        {"reject_integrator_gain", ODRIVE_CAN_FLOAT_FIELD_INTEGRATOR_GAIN},
    };
    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i) {
        if (strcmp(vector->mode, fields[i].mode) == 0) {
            return fields[i].field;
        }
    }
    fprintf(stderr, "protocol vector line %zu: unknown mode %s\n", vector->line, vector->mode);
    exit(EXIT_FAILURE);
}

/**
 * @brief 读取 CTest 提供的测试向量文件并运行其中全部用例。
 * @param[in] argc 参数个数，包含程序名。
 * @param[in] argv 参数数组，程序名后的第一项是测试向量文件路径。
 * @param[in] check_encode 当前固件的编码检查。
 * @param[in] check_decode 当前固件的解码检查。
 * @return 全部用例通过且文件关闭成功时返回 EXIT_SUCCESS，否则返回 EXIT_FAILURE。
 */
static int run_vectors(int argc, char **argv, void (*check_encode)(const vector_t *),
                       void (*check_decode)(const vector_t *))
{
    if (argc != 2) {
        fprintf(stderr, "usage: %s protocol-vector-file\n", argv[0]);
        return EXIT_FAILURE;
    }
    FILE *input = fopen(argv[1], "r");
    if (input == NULL) {
        perror(argv[1]);
        return EXIT_FAILURE;
    }
    char line[256];
    size_t line_number = 0;
    size_t case_count = 0;
    while (fgets(line, sizeof(line), input) != NULL) {
        vector_t vector = {.line = ++line_number};
        if (line[0] == '#' || line[0] == '\n') {
            continue;
        }
        ++case_count;
        read_vector(&vector, line);
        if (strncmp(vector.mode, "reject_", 7) == 0) {
            check_encode(&vector);
        } else {
            bool both = strcmp(vector.mode, "both") == 0;
            CHECK(&vector, both || strcmp(vector.mode, "decode") == 0);
            check_decode(&vector);
            if (both) {
                check_encode(&vector);
            }
        }
    }
    if (ferror(input)) {
        perror(argv[1]);
        fclose(input);
        return EXIT_FAILURE;
    }
    if (fclose(input) != 0) {
        perror(argv[1]);
        return EXIT_FAILURE;
    }
    if (case_count == 0) {
        fputs("protocol fixture contains no vectors\n", stderr);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

#endif
