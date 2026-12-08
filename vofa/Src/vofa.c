#include "vofa.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"

#define VOFA_MAX_LENGTH 32

static char command_buffer[VOFA_MAX_LENGTH];

static uint8_t command_length = 0;

static Vofa_Callback_t vofa_callback = NULL;

static uint8_t Vofa_CheckKey(const char *key){
    if (key == NULL || *key == '\0') {
        return 0;
    }

    if (!((*key >= 'A' && *key <= 'Z') || (*key >= 'a' && *key <= 'z'))) {
        return 0;
    }
    

    return 1;
}

static void Vofa_Prase(void){
    char *equal_sign;
    char *end_pointer;
    float value;

    equal_sign = strchr(command_buffer, '=');
    if (equal_sign == NULL) {
        return;
    }
    *equal_sign = '\0';

    if (!Vofa_CheckKey(command_buffer)) {
        return;
    }
    value = strtof(equal_sign + 1, &end_pointer);
    if (end_pointer == equal_sign + 1 || *end_pointer != '\0' || !isfinite(value)) {
        return;
    }
    if (vofa_callback != NULL){
        vofa_callback(command_buffer, value);
    }
}

void Vofa_Init(Vofa_Callback_t callback){
    vofa_callback = callback;
    command_length = 0;
    memset(command_buffer, 0, sizeof(command_buffer));
}

void Vofa_InputByte(uint8_t byte){
    if (byte == '!'){
        if (command_length > 0){
            command_buffer[command_length] = '\0';
            Vofa_Prase();
        }

        command_length = 0;
        return;
    }
    if (byte == '\r' || byte == '\n' || byte == ' ' || byte == '\t'){
        return;
    }
    if (command_length >= VOFA_MAX_LENGTH - 1){
        command_length = 0;
        return;
    }
    command_buffer[command_length++] = (char)byte;
}