# Secure Parcel Dropbox: Two-Factor Access on STM32 with FreeRTOS

Low-power secure parcel dropbox on the STM32L475 IoT Discovery board. FreeRTOS tasks coordinate time-of-flight package detection, NFC phone authentication, a lock PWM and WiFi notifications through a queue-driven state machine.

*ECEN 501 Embedded Systems final project, Santa Clara University.*

> **Status:** work in progress. The FreeRTOS skeleton (state machine, event queue, button interrupt, state timeouts, memory monitor) is in place; sensors, NFC authentication and WiFi are being added.

## Overview

This project implements an authenticated parcel dropbox on the STM32L475 IoT Discovery Node (B-L475E-IOT01A1). A courier's button press opens the chute, and a time-of-flight sensor confirms when a package is placed or removed. The owner unlocks the box by tapping a phone on the onboard NFC tag, with a hand gesture as a second factor; a failed attempt triggers a timed alarm.

FreeRTOS tasks communicate through a message queue, task notifications and mutexes, while a central state machine (Idle, Delivery, Package Stored, Retrieval, Alarm) controls the system and reports events to a phone over WiFi. The design uses interrupts and low-power sleep modes to minimize power consumption.


## Edit History
* 11/24/26 Added the project to STM32IDE through generating the code
    * Built the project

* 11/27/26 Add the BSP drivers
    * Ensure the BSP Drivers are in the 

* Moved to branch phase 4 where we will implement the TOFL and use it to move through the different states.
    * To move from delivery to package stored, we must have a TOFL reading of below 75 for 10 differenet readings. We will have 30 possible readings and once we have a counter that hits it 10 times over 30 seconds, with 1 reading a second, we move to the next state and end the task. This task is only run when we have a button pressed the previous state was idle and the current state is delivery. If this is not done, the task will trigger to move back to the idle state (Delivery Task)
    * Package retrieval Task. A button press stats a sequece, we are looking for 3 triggers. Over a 1 minute time, there is a first reading of below 75, a second reading of above 150 but below 300, a third reading of belore 75 again. These readings do not have to be sequential, but we need to ensure they happen in that order. Once reading allows the next readint to occur.
    * I added NFC Sensor package