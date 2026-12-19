/* ========================================
 *
 * Copyright YOUR COMPANY, THE YEAR
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 *
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF your company.
 *
 * ========================================
*/
#include "project.h"
#include <stdio.h>
#include <string.h>

#define USB_BUF_SIZE  64 // the max bytes that the USB can take is 64 at a time
#define LINE_BUF_SIZE 256 // but we want lines to potentially be longer (so we'd just load two USB buffers)

volatile uint8 state = 0;
volatile uint8 reset = 0;
CY_ISR(Button_ISR)
{
    /* toggle PWM enabler: read it, write the opposite */
    if(state == 0){
        state = 1;
        
    }
    else {
        state = 0;
    }
}
CY_ISR(Reset_ISR) //enable flag to reset to starting point
{
    reset = 1;
}
float setVal(char command){
    uint8 index = 0;    // this is the index we will use to iterate through the message
    char print[96];     // this is the default message to print stuff with
    char msg[96];       // this is the string to build up from UART input
    char c;             // this is the character we use to store inputs from UART (one character at a time)
    float cmd;          // this is the output value
    sprintf(print, "Command is %c, what value would you like to set? \r\n", command);
    UART_PutString(print);
   
    // Character inputs in buffer
    while (index < sizeof(msg) - 1){
        c = UART_GetChar();
        if (c == 0 || c == '\n') continue;      // Zeros are only returned when nothing is typed.
        // '0' (type character, not number) is returned when you press the 0 key in a keyboard
        // Gemini update: When we type "enter" on a keyboard in PuTTY, it returns '\r\n.' We can simply ignore \n (by continuing)
        if (c == '\r') break;                   //we stop grabbing new characters once we see \r
        msg[index++] = c;                       // if it's not a zero or a line break, then we just update it
    }
    msg[index] = '\0';                          // terminate the String with a \0

    sprintf(print, "%c %s \r\n", command, msg); //printing the command right back as soon as we are finished (i.e. when the UART sees '\r')
    UART_PutString(print);
    if (sscanf(msg, "%f", &cmd) == 1){
        // a note: Our messages are formatted "B 37.4," with a space in the middle. sscanf() simply ignores the space
        // the space should be included in our msg string, but not the actual output
        sprintf(msg, "value to set: %f \r\n", cmd);
        UART_PutString(msg);
        return cmd;
    }
    else{
        UART_PutString("Error in returning value \n");
        return 0.0;
    }
}

int main(void)
{   
    char lineBuf[LINE_BUF_SIZE];
    uint8 usbBuf[USB_BUF_SIZE]; // we need to first load our USB messages as uints, then we convert to char
    char output[300];
    char mode[10] = "loop";
    char oldMode[10] = "loop";
    char tempMode[10];
    float modeSet = 0.0f; // this is a float to allow us to use the same float function setVal
    // we set mode to a char through a series of if statements below

    uint8 lineIndex = 0; // these two things are used to upload values from RPi
    char nodeId[16] = "";

    float posX = 0.0f; // store car position, quality, etc from RPi
    float posY = 0.0f;
    float posZ = 0.0f;
    int qual = 0;
    float heading = 0.0f;
    int segmentIndex = 0;
    float turn_angle = 0.0f;
    float ptX = 0.0f;
    float ptY = 0.0f;
    float lookAhead = 0.0f;

    float motor_bias = 720; //PWM values for motor and servo (using basic proportional controller)
    float motor_duty = 0.0f;
    float servo_bias = 1360;
    float servo_KP = -10;
    float servo_duty = 0.0f;
    
    char c; // used for updated parameters via PuTTY
    float t; // time for telemetry purposes
    
    
    CyGlobalIntEnable; /* Enable global interrupts. */
    isr_Button_StartEx(Button_ISR);
    isr_Reset_StartEx(Reset_ISR);

    // initializing stuff!
    UART_Start();
    UART_PutString("Starting... \r\n");
    Servo_PWM_Start();
    Motor_PWM_Start();    
    
    USBUART_Start(0u, USBUART_5V_OPERATION);
    while(0u == USBUART_GetConfiguration()){
        // wait
    }
    
    for(;;)
    { // every loop, check to see what is in the buffer from the XBee
        t = Timer_GetTime(); // or something like that 
        while (UART_GetRxBufferSize() > 0u) {
            c = (char)UART_GetChar(); // reset if 'r' is typed by Xbee
            if (c == 'r') {
                reset = 1;
            }
            else if (c == 'e'){ // enable/disable if 'e' is typed
                if (state == 0){
                    state = 1;
                }
                else {
                    state = 0;
                }
            }
            else if (state == 0) { // only adjust key parameters when disabled
                if (c != 0){
                    switch (c){
                        case 'b':
                            servo_bias = setVal(c);
                            sprintf(output, "value actually set: %f \r\n", servo_bias);
                            break;
                        case 'p':
                            servo_KP = setVal(c);
                            sprintf(output, "value actually set: %f \r\n", servo_KP);                            break;
                        case 'B':
                            motor_bias = setVal(c);
                            sprintf(output, "value actually set: %f \r\n", motor_bias);
                            break;
                        case 'd':
                            lookAhead = setVal(c);
                            sprintf(output, "value actually set: %f \r\n", lookAhead);
                            UART_PutString(output);
                            sprintf(output, "d %f,\r\n", lookAhead);
                            USBUART_PutString(output);
                            break;
                        case 'm':
// mode values are converted from numbers: 0 is loop, 1 is once, 2 is follow, 3 is tab
                            snprintf(oldMode, sizeof(oldMode), "%s", mode);
                            modeSet = setVal(c);
                            if (modeSet == 0){
                                snprintf(mode, sizeof(mode), "loop");
                                state = 1; // enable the car after changing the mode
                            }
                            else if (modeSet == 1){
                                snprintf(mode, sizeof(mode), "once");
                                state = 1; // enable the car after changing the mode
                            }
                            else if (modeSet == 2){
                                snprintf(mode, sizeof(mode), "follow");
                                state = 1; // enable the car after changing the mode
                            }
                            else if (modeSet == 3){
                                snprintf(mode, sizeof(mode), "tab");
                                state = 1; // enable the car after changing the mode
                            }
                            else if (modeSet == 4){
                                snprintf(mode, sizeof(mode), "back");
                                state = 1;
                            }
                            sprintf(output, "value actually set: %s \r\n", mode);
                            UART_PutString(output);
                            sprintf(output, "m %s,\r\n", mode);
                            USBUART_PutString(output);
                            break;
                        default:
                            sprintf(output, "Command is wrong \r\n");
                            break;
                    }
                    UART_PutString(output);
                    sprintf(output, "Final values: Servo Bias = %f, Servo Kp = %f, Motor Bias = %f, lookAhead=%f, mode = %s\r\n", 
                        servo_bias, servo_KP, motor_bias, lookAhead, mode);
                    UART_PutString(output);
                }
            }
        }
           /*     if (state == 1){
            snprintf(mode, sizeof(mode), "%s", oldMode);
        }*/

        if (reset == 1){
            if (0u != USBUART_GetConfiguration() && 0u != USBUART_CDCIsReady()){
                reset = 0;
                USBUART_PutString("r,"); // trigger the reset command to the RPi
            }
        }

        // if the USB connection is changed, then update stuff
        if (0u != USBUART_IsConfigurationChanged()){
            // also make sure that the configuration is actually set
            // (getConfiguration returns 0 when the RPi hasn't configured the PSoC USB connection yet)
            if (0u != USBUART_GetConfiguration()){
                USBUART_CDC_Init();
                lineIndex = 0;
            }
        }
        if (0u != USBUART_GetConfiguration()){
            if (0u != USBUART_DataIsReady()){
                uint16 count = USBUART_GetAll(usbBuf); // this stores the USB data in usbBuf and stores the number of bytes in count
// key distinction: we use lineBuf to load the entire line, but usbBuf to store the USB buffers one at a time
// our lines are super long, so we need multiple usb buffers (each buffer is 64 bytes, but our lines can be 256 bytes)
                // if the car is enabled, for loop to grab all characters in the buffer
                for (uint16 i = 0; i < count; i++){
                    char c = (char)usbBuf[i];
                    if (c == '\r'){
                        continue; // ignore return key
                    }
                    else if (c == '\n'){ // terminate if we see a new line character
                        lineBuf[lineIndex] = '\0';
                        // use sscanf to process all key values from RPi and print them out
                        int n = sscanf(lineBuf, "mode: %9[^,], node_id: %15[^,], quality: %d, pos: (%f, %f, %f), pathPoint: (%f, %f), heading: %f, turn_angle: %f, segmentIndex: %d;",
                            tempMode, nodeId, &qual, &posX, &posY, &posZ, &ptX, &ptY, &heading, &turn_angle, &segmentIndex);
                        if (n == 11)
                        {
                            uint8 tempSegmentIndex = (uint8)segmentIndex;
                            if (strcmp(tempMode, mode) != 0){
                                if (strcmp(tempMode, "stop") != 0){
                                    state = 1;
                                }
                                snprintf(oldMode, sizeof(oldMode), "%s", mode);
                                snprintf(mode, sizeof(mode), "%s", tempMode);
                            }
                            if (strcmp(tempMode, "stop") == 0){
                                state = 0;
                            }
                            if (state == 1){
                                // snprintf(output, sizeof(output), "mode: %s, node_id: %s, quality: %d, pos: (%.3f, %.3f), pathPoint: (%.3f, %.3f), heading: %.3f, turn_angle: %.3f, segmentIndex: %d; \r\n", 
                                // mode, nodeId, qual, posX, posY, ptX, ptY, heading, turn_angle, tempSegmentIndex);
                                snprintf(output, sizeof(output, "%s, %s, %.3f, %.3f, %.3f, %.3f, %.3f, %d \r\n", mode, nodeId, posX, posY, ptX, ptY, turn_angle, tempSegmentIndex))
                                UART_PutString(output);
                            }

            // for reference, stop mode is only enabled when RPi is at the end of the path/really close to the following target
                            }
                        else // if not in format, then just print the entire thing out on the XBee ()
                        {
                            // snprintf(output, sizeof(output), "Non-telemetry message: %u, %s \r\n", n, lineBuf);
                            // UART_PutString(output);
                        }
                        lineIndex = 0; // reset the line index to 0 for the next line
                    }
                    else if (lineIndex < (LINE_BUF_SIZE - 1)){ // load lineBuf values, as long as we aren't at the end of our line array length
                        lineBuf[lineIndex++] = c;
                    }
                    else{  // this would be to just start over
                        lineIndex = 0;
                    }
                }
            }
            // else{UART_PutString("data not ready \r\n");}
        }        

        if (state == 0 || strcmp(mode, "stop") == 0){ // disabled mode - status light off, motor off
            state = 0;
            LED_Write(0);
            Servo_PWM_WriteCompare(1360); // center servo
            Motor_PWM_WriteCompare(0);
        }
        else { // enabled mode - status light on, motor and servo on
            LED_Write(1);
            motor_duty = motor_bias;
            servo_duty = servo_KP * turn_angle + servo_bias;
            // positive turn angle means to turn left, but increasing servo_duty turns right, so expect negative Servo KP
            // values for KP should be around -10 -> my initial thoughts are that we want max turning for deviations of over 90 degrees
            if (servo_duty > 1720){
                servo_duty = 1720;
            }
            if (servo_duty < 1040){
                servo_duty = 1040;
            }
            
            Servo_PWM_WriteCompare(servo_duty);
            Motor_PWM_WriteCompare(motor_duty);
        }
    }
}

/* [] END OF FILE */
