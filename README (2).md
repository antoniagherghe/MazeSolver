# NXP Line Follower: Robot and Software Reference

Reference for writing the line-following and maze-solving software for a two-wheel, differential-drive robot built on the **FRDM-MCXN947** and the **NXPCUP shield**.

**Contents:** 1 Read first | 2 Overview | 3 Hardware | 4 Board and tools | 5 Details the code depends on | 6 Pin map | 7 Official code | 8 Line-following logic | 9 Competition rules | 10 Coding session plan | 11 Maze algorithm | 12 Datasheet notes

**Where the information comes from**

| Tag | Meaning |
|---|---|
| **[G]** | The build guide (NXP-Linefollower repo) |
| **[S]** | The shield schematic, file `NXPCup_FRDM-MCXN947_Shield_RevB.pdf` |
| **[R]** | NXP Cup Rulebook, season 2026/2027 |
| **[O]** | Rules of your own event, as you described them |
| **[C]** | Calculated here from the guide's values |
| **[E]** | General engineering knowledge, not stated in the guide. Check on your robot |
| **TODO** | Not documented in the sources read. You must measure it or look it up |

---

## 1. Read this first

1. **You cannot change code between attempts.** One program must contain everything: both reading attempts, the final attempt and a fallback.
2. **The map from the reading attempts must survive until the final attempt.** If the robot is switched off or reset, anything kept only in RAM is lost. Save it to flash (section 11.6).
3. **Place the robot at the same spot, facing the same way, in all 3 attempts.** The stored path only makes sense from the same start.
4. **The sensor polarity is not stated in the guide.** Test it first (section 10, step 1).
5. **There are no documented wheel encoders.** The robot cannot measure distance, only time. Turns must end when the sensors see the line, not after a fixed time.

---

## 2. Robot overview

| Item | Value |
|---|---|
| Drive | Differential: 2 driven rear wheels and 1 ball caster [G] |
| Steering | Only by left/right speed difference; there is no steering servo |
| Line sensing | 8 infrared reflective sensors, digital output (0/1) [G] |
| Controller | NXP FRDM-MCXN947 [G] |
| Motor drivers | 2 x DRV8833 modules, one per motor [G] |
| Power | 7.4 V 2200 mAh LiPo, with a 5 V regulator [G] |

Signal path:

```
Line -> IR sensors -> LM339 comparators -> GPIO inputs -> MCU
MCU  -> PWM / direction signals -> DRV8833 -> motors
LiPo -> S1 switch -> motor supply, and 5 V regulator -> board and sensors
```

---

## 3. Hardware list

### 3.1 Car [G]

| Part | Qty | Details |
|---|---|---|
| FRDM-MCXN947 | 1 | NXP development board |
| NXPCUP shield | 1 | Rev A or Rev B. **Check which is printed on your PCB** |
| DC motor 25GA-370 | 2 | 6-12 V, about 1000 RPM at 12 V, D-shaft |
| Wheel | 2 | 65 mm diameter |
| HEX adapter | 2 | Set screw goes on the flat of the shaft |
| Ball caster | 1 | 1/2 inch metal ball |
| Line sensor array | 1 | 8 IR sensors, with ribbon cable |
| LiPo battery | 1 | 7.4 V (2S), 2200 mAh, 30C, XT60 |
| M3 x 6 mm screws | 16 | |
| M3 spacers | 4 + 2 | 20 mm for the board, 10 mm for the sensors |

### 3.2 Shield, Rev B [G]

| Ref | Part | What it means for you |
|---|---|---|
| U1 | MP1584EN buck converter | Set to 5 V with its own trimmer **before** connecting the board. Rated 5 V at 3 A |
| U2, U3 | DRV8833 | One motor each |
| U4-U7 | LM339 quad comparators | Turn analog sensor levels into 0/1 |
| RV1 | 10 kOhm potentiometer | **Detection threshold for all 8 of your sensors, S10-S17** [S] |
| RV2 | 10 kOhm potentiometer | Threshold for a second, optional bank S00-S07. Not used by this robot [S]. Not present on Rev A |
| R1-R20 | 10 kOhm | Pull-ups |
| D1 | 1N5822 Schottky | Sits between the 5 V regulator and the board's 5 V pin [S]. **It does not protect against a reversed battery** |
| S1 | Slide switch | Main power |
| SW1 | 4-position DIP switch | **Keep position 3 ON and do not use it** [G]. ON reads as 1, OFF as 0 [S]. Use 1, 2 and 4 to select modes |
| J10 | XT60 | Battery |
| J11, J12 | Screw terminals | J11 = motor 1 (driver U2), J12 = motor 2 (driver U3) [S] |
| J15 | Jumper | Camera supply selection (5 V recommended) |
| **J8** | 2x5 header | **Line sensor ribbon, S10-S17** [S] |
| J7 | 2x5 header | Second sensor bank, S00-S07. Not used |
| J3, J9 | Headers | Camera. Not used |

> **Which connector for the sensor ribbon?** The car assembly page says J1, but the schematic shows J1 going to the FRDM board and the sensors S10-S17 on **J8**. Use J8 on Rev B. On Rev A, check the marking on the PCB first. Match pin 1 at both ends.

J8 pinout [S]:

| Pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| Signal | GND | S10 | S11 | S12 | S13 | S14 | S15 | S16 | S17 | 5 V |

---

## 4. Microcontroller and tools

### 4.1 FRDM-MCXN947

| Item | Value |
|---|---|
| Core | Arm Cortex-M33 (dual core), up to 150 MHz |
| Memory | 2 MB flash, 512 KB RAM |
| Peripherals you need | GPIO (sensors, direction), CTIMER (PWM), a periodic timer, UART (debug) |
| Programming and debug | USB-C connector **J17**, labeled MCU-LINK [G] |
| I/O level | 3.3 V. Do not feed 5 V signals into MCU pins unless the datasheet allows it for that pin [E] |

### 4.2 Toolchain [G]

- MCUXpresso IDE (needs a free NXP account)
- MCXN947 SDK, installed from inside the IDE
- MCUXpresso Config Tools, for pins, clocks and peripherals
- Starting project: `code/NXP_line_follower.zip` in the guide's repo

Setup order:

1. Connect J17 and check that the board's LED demo runs.
2. Install the IDE, SDK and Config Tools.
3. Import, build and run the SDK example `led_blinky`.
4. Import the ZIP: File > Import > General > Existing Projects into Workspace > Select archive file.
5. Build, then debug with the **MCU-LINK CMSIS-DAP** probe.

### 4.3 Clock warning

The guide describes the clock setup `BOARD_BootClockFRO12M()`, which runs at **12 MHz**, not 150 MHz [G]. Check the clock in your project. Any delay, SysTick or PWM value calculated for one clock will be wrong after you change it.

---

## 5. Details the code depends on

### 5.1 Line sensors

| Item | Value |
|---|---|
| Names | S10 to S17 (8 sensors) |
| Physical order | S10 leftmost, S17 rightmost. **May be reversed on some builds** [G] |
| Output | Digital only. You cannot read how dark a surface is |
| Height above track | 3-5 mm, parallel to the ground [G] |
| Individual read | `raw_S10()` to `raw_S17()`, each returns 0 or 1 [G] |
| Combined read | `read_sensors()`, returns one byte [G] |
| Pin macros | `BOARD_INITPINS_Sx_GPIO` and `BOARD_INITPINS_Sx_GPIO_PIN`, x = 10 to 17 [G] |
| Spacing between sensors | **TODO:** measure in mm |
| Distance from sensor bar to wheel axle | **TODO:** measure in mm |
| Polarity | Output is **1 when the sensor's voltage is above the RV1 threshold**, 0 when below [S]. On most IR arrays black gives the higher voltage, so black is probably 1 [E]. **Test it** |

**Bit order** of `read_sensors()` [G]:

| Bit | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| Sensor | S10 | S11 | S12 | S13 | S14 | S15 | S16 | S17 |
| Position | far left | | | centre-left | centre-right | | | far right |

> **The byte looks mirrored when printed.** Binary is written with bit 7 first, so S17 (right) appears on the left of the screen.

**Normalize first.** Convert the reading once, in one place, so that **1 always means black line**. The rest of the code should never deal with raw polarity.

### 5.2 Sensor calibration

Calibration is done in hardware, with the potentiometers:

1. Fix the sensor height at 3-5 mm.
2. Put the array over white. All 8 sensors should agree.
3. Move each sensor over the black line. Only that sensor should change.
4. Turn **RV1** until both cases are stable. RV1 sets all 8 sensors at once; they cannot be adjusted one by one.
5. Repeat in the lighting of the competition hall. Sunlight and strong lamps contain infrared [E].

### 5.3 Motors

| Item | Value |
|---|---|
| Function | `HbridgeSpeed(&g_hbridge, speed1, speed2)` [G] |
| Range | -100 to +100. Sign is direction, magnitude is PWM duty in % |
| Out of range | The guide says values are clamped. Clamp in your own code too |
| `speed1` | Motor 1, **right** according to the programming page |
| `speed2` | Motor 2, **left** according to the programming page |
| Dead zone | Motors may not move below about 20 [G] |
| Coast | Speeds 0, 0. Motors are released and roll to a stop |
| Brake | `HbridgeBrake(&g_hbridge)`. Motor terminals are shorted, so it stops faster |
| PWM source | CTIMER [G] |
| PWM frequency, timer, channels | **TODO:** read from the project |

> **Left/right conflict.** The official code treats motor 1 as the **right** motor. The assembly page says J11 (motor 1) is usually left. For the official examples to work unchanged, the right motor must be on J11 and the left motor on J12. Test it in section 10, step 2.

If a wheel turns backward, swap its two wires at the terminal [G], or invert the sign in one place in software. Do not do both.

**DRV8833 input logic** (per H-bridge):

| IN1 | IN2 | Result |
|---|---|---|
| 1 | 0 | Forward |
| 0 | 1 | Reverse |
| 0 | 0 | Coast |
| 1 | 1 | Brake |

Notes:

- Both bridges of each DRV8833 are wired together for one motor [S], so each motor has only two control signals: IN1 and IN2.
- The driver's fault and sleep pins are not connected to the MCU [S], so the code cannot detect a driver fault.
- If you configure a CTIMER yourself, one of its 4 match channels is used for the PWM period, leaving 3 outputs per timer.
- Avoid sudden full forward to full reverse changes. They cause current peaks that can trip the driver's protection or reset the board [E].

### 5.4 Speed and loop timing

The guide suggests a control loop of **100-200 Hz** (every 5-10 ms) [G].

Estimated top speed [C]: 1000 RPM at 12 V is about 617 RPM at 7.4 V. A 65 mm wheel travels 204 mm per turn, so the theoretical no-load maximum is about **2.1 m/s**. Real speed will be lower.

Distance travelled between two control updates [C]:

| Robot speed | 100 Hz | 200 Hz | 500 Hz | 1000 Hz |
|---|---|---|---|---|
| 0.5 m/s | 5 mm | 2.5 mm | 1 mm | 0.5 mm |
| 1.0 m/s | 10 mm | 5 mm | 2 mm | 1 mm |
| 2.0 m/s | 20 mm | 10 mm | 4 mm | 2 mm |

At 2 m/s and 100 Hz the robot moves a full 2 cm line width between updates. Start at 200 Hz and go to 500-1000 Hz for fast runs.

- Use a **fixed period** from a timer, not a delay at the end of the loop.
- Do not print over UART on every loop. It can block and change your timing.

### 5.5 Power

| Item | Value |
|---|---|
| Nominal battery voltage | 7.4 V |
| Fully charged | 8.4 V (4.2 V per cell, never exceed) |
| Recommended stop | About 3.3-3.5 V per cell, 6.6-7.0 V total [E] |
| 5 V rail (regulator output) | 5.0 V +/- 0.25 V [G] |
| 5 V at the board and sensors | Slightly lower, because of diode D1 [S] |
| 3.3 V rail | 3.3 V +/- 0.15 V [G] |

**Check the battery polarity every time.** The battery goes through switch S1 straight to the motor drivers and regulator [S], so a reversed battery can destroy them.

The same PWM value gives **more speed on a full battery**. Tune and race at a similar charge level, and write down the voltage with each set of gains.

---

## 6. Pin map

The pins are already configured in the provided project [G], so you normally use the names and not the numbers. The header pins below are from the Rev B schematic [S]. To get the MCU pin, open Config Tools > Pins in the project.

| Signal | Shield header pin | MCU pin | Notes |
|---|---|---|---|
| S10 | J2-15 | TODO | Far left, bit 0 |
| S11 | J2-13 | TODO | Bit 1 |
| S12 | J2-11 | TODO | Bit 2 |
| S13 | J2-9 | TODO | Bit 3, centre-left |
| S14 | J2-7 | TODO | Bit 4, centre-right |
| S15 | J2-5 | TODO | Bit 5 |
| S16 | J2-3 | TODO | Bit 6 |
| S17 | J2-1 | TODO | Far right, bit 7 |
| Motor 1, IN1 | J1-8 | TODO | Net `IN1&3_M1` |
| Motor 1, IN2 | J1-12 | TODO | Net `IN2&4_M1` |
| Motor 2, IN1 | J1-6 | TODO | Net `IN1&3_M2` |
| Motor 2, IN2 | J1-10 | TODO | Net `IN2&4_M2` |
| DIP1 | J5-15 | TODO | Free for mode selection |
| DIP2 | J5-11 | TODO | Free for mode selection |
| DIP3 | J5-9 | - | Keep ON, do not use |
| DIP4 | J5-7 | TODO | Free for mode selection |
| Start button | On the FRDM board | TODO | Choose one of the user buttons |

Check whether the project already configures the DIP switches and a button as inputs. The guide does not mention them, so you may have to add them in Config Tools.

---

## 7. Official code from the guide

This code is copied from the guide's programming page; the repository states an MIT license for its software. The sensor and motor functions are part of the provided project, and their pins and PWM are already configured there.

### 7.1 Read one sensor

Each function returns 0 or 1.

```c
static inline uint8_t raw_S10(void) {
    return GPIO_PinRead(BOARD_INITPINS_S10_GPIO, BOARD_INITPINS_S10_GPIO_PIN);
}

static inline uint8_t raw_S11(void) {
    return GPIO_PinRead(BOARD_INITPINS_S11_GPIO, BOARD_INITPINS_S11_GPIO_PIN);
}

static inline uint8_t raw_S12(void) {
    return GPIO_PinRead(BOARD_INITPINS_S12_GPIO, BOARD_INITPINS_S12_GPIO_PIN);
}

static inline uint8_t raw_S13(void) {
    return GPIO_PinRead(BOARD_INITPINS_S13_GPIO, BOARD_INITPINS_S13_GPIO_PIN);
}

static inline uint8_t raw_S14(void) {
    return GPIO_PinRead(BOARD_INITPINS_S14_GPIO, BOARD_INITPINS_S14_GPIO_PIN);
}

static inline uint8_t raw_S15(void) {
    return GPIO_PinRead(BOARD_INITPINS_S15_GPIO, BOARD_INITPINS_S15_GPIO_PIN);
}

static inline uint8_t raw_S16(void) {
    return GPIO_PinRead(BOARD_INITPINS_S16_GPIO, BOARD_INITPINS_S16_GPIO_PIN);
}

static inline uint8_t raw_S17(void) {
    return GPIO_PinRead(BOARD_INITPINS_S17_GPIO, BOARD_INITPINS_S17_GPIO_PIN);
}
```

### 7.2 Read all sensors into one byte

The guide presents this as a function you can create, so check whether your project already has it.

```c
uint8_t read_sensors(void)
{
    uint8_t sensors = 0;

    if (raw_S10()) sensors |= (1 << 0);
    if (raw_S11()) sensors |= (1 << 1);
    if (raw_S12()) sensors |= (1 << 2);
    if (raw_S13()) sensors |= (1 << 3);
    if (raw_S14()) sensors |= (1 << 4);
    if (raw_S15()) sensors |= (1 << 5);
    if (raw_S16()) sensors |= (1 << 6);
    if (raw_S17()) sensors |= (1 << 7);

    return sensors;
}
```

Result: `0bS17_S16_S15_S14_S13_S12_S11_S10`

### 7.3 Motor functions

```c
void HbridgeSpeed(hbridge_t *hbridge, int16_t speed1, int16_t speed2);
void HbridgeBrake(hbridge_t *hbridge);
```

`speed1` is the **right** motor and `speed2` is the **left** motor, each from -100 to +100.

```c
HbridgeSpeed(&g_hbridge, 50, 50);    // Both motors at 50% speed forward
HbridgeSpeed(&g_hbridge, 70, 30);    // Right motor faster, left motor slower  (turns left)
HbridgeSpeed(&g_hbridge, 30, 70);    // Left motor faster, right motor slower  (turns right)
HbridgeSpeed(&g_hbridge, -50, -50);  // Both motors at 50% speed reverse
HbridgeSpeed(&g_hbridge, 0, 0);      // Both motors stopped
HbridgeSpeed(&g_hbridge, 50, -50);   // Right forward, left reverse = spin left
HbridgeSpeed(&g_hbridge, -50, 50);   // Right reverse, left forward = spin right
```

Brake before changing direction:

```c
HbridgeSpeed(&g_hbridge, 50, 50);    // Moving forward
// Need to reverse quickly
HbridgeBrake(&g_hbridge);            // Brake first
delay_ms(100);                       // Wait for motors to stop
HbridgeSpeed(&g_hbridge, -50, -50);  // Now reverse
```

The guide uses `delay_ms()` without showing its definition. Check that your project has it. Release the brake with `HbridgeSpeed(&g_hbridge, 0, 0)` once the robot has stopped.

### 7.4 Names from the SDK blinky example

| Name | What it does |
|---|---|
| `BOARD_BootClockFRO12M()` | Sets the clock to 12 MHz |
| `SysTick_Config(12000000UL)` | Calls `SysTick_Handler` once per second at 12 MHz |
| `SysTick_Handler` | Runs on every SysTick; the example toggles the red LED here |
| `LED_RED_INIT(LOGIC_LED_OFF)` | Sets up the red LED, off |
| `GPIO_PinRead()`, `GPIO_PinWrite()`, `GPIO_PortToggle()` | Read, set or toggle a pin |

---

## 8. Line-following logic

This section is general engineering guidance [E], applied to this robot. It describes behaviour, not code.

### 8.1 Each control cycle

1. Read all 8 sensors.
2. Normalize, so 1 = black.
3. Recognize the pattern: normal line, line lost, intersection, or stop mark.
4. Calculate the line position and the error.
5. Calculate the steering correction (PD or PID).
6. Calculate left and right speeds, then limit them.
7. Send the speeds to the motors.

### 8.2 Line position

Give each sensor a weight and average the weights of the sensors that see black:

| Sensor | S10 | S11 | S12 | S13 | S14 | S15 | S16 | S17 |
|---|---|---|---|---|---|---|---|---|
| Weight | -7 | -5 | -3 | -1 | +1 | +3 | +5 | +7 |

- `position = sum of active weights / number of active sensors`
- 0 is centred, negative means the line is to the left, positive to the right.
- If no sensor is active, do not calculate: that would divide by zero. Go to line recovery.

Examples: S13 and S14 active gives 0. S14 only gives +1. S16 and S17 active gives +6.

### 8.3 Steering control

- `correction = Kp x error + Ki x accumulated error + Kd x change in error`
- `left speed = base speed + correction`
- `right speed = base speed - correction`
- In `HbridgeSpeed` the **right** speed goes first, then the left.

With the weights above, a line to the right gives a positive correction, so the left wheel speeds up and the robot turns right.

| Term | Effect | Too high |
|---|---|---|
| Kp | Pulls the robot back to the line | Fast left-right oscillation |
| Kd | Damps oscillation, helps in curves | Jerky, noisy motion |
| Ki | Corrects constant drift | Slow swinging, overshoot |

- Start with **PD only** (Ki = 0). Add Ki only if the robot always runs to one side.
- If you use Ki, limit the accumulated value and reset it when the line is lost.
- The sensors are digital, so the position changes in steps. This makes the Kd term spiky; light filtering helps.
- Kd and Ki depend on the loop period. Retune if you change the frequency.

### 8.4 Sensor patterns

After normalization (1 = black). Read left to right, S10 to S17.

| Pattern | Likely meaning | Reaction |
|---|---|---|
| `00011000` | Centred | Full base speed |
| `00001100` | Line slightly right | Small right correction |
| `00000011` | Line far right | Strong right correction, lower speed |
| `11111000` or `00011111` | Sharp 90 degree corner or side branch | Slow down, remember the side |
| `11111111` | Crossing, T-junction, **or the black box at the end** | Keep going a short distance and check again (section 11.2) |
| `00000000` | Dead end, or line lost | See 8.5 |
| Two separate groups | Branch, or angled crossing | Follow the group nearest the last position |

Require a special pattern to last for several cycles before acting on it, so that one noisy reading does not trigger a stop.

### 8.5 When all sensors see white

There are two different cases. The last line position tells them apart:

| Last position before white | Meaning | Reaction |
|---|---|---|
| Near the centre | Dead end | Turn around (go back) |
| Near one edge | The robot slipped off in a curve | Turn toward that side until the line is found |

If the line is not found within a time limit, stop the motors. On your event, leaving the maze ends that attempt [O], so go slowly enough that this does not happen in the reading attempts.

### 8.6 Motor output rules

- Limit both speeds to -100 to +100.
- Compensate for the dead zone: a nonzero command below about 20 may not move the wheel.
- If one motor is faster than the other, apply a fixed trim factor to it.
- Ramp up at the start to avoid wheel slip.
- Lower the base speed as the error grows, and raise it on straights.

### 8.7 Suggested states

| State | Behaviour | Leaves when |
|---|---|---|
| INIT | Motors off, set up, load the saved path, read the DIP switches | Setup done |
| WAIT_START | Motors off | Start button pressed |
| FOLLOW | Normal line following | Junction, dead end, or line lost |
| JUNCTION | Move forward slowly, find the exits, choose one | Choice made |
| TURN | Rotate left, right or around | Centre sensors find the new line |
| RECOVERY | Search toward the last side | Line found, or timeout |
| FINISHED | Brake, release, save the path | New attempt started |
| FAILED | Motors off, keep the older saved path | New attempt started |

Keep the motors off at power-up. The robot should move only after the start button is pressed.

### 8.8 Parameters to keep in one place

Put these together in one configuration file, so tuning never means searching through the code.

| Parameter | Starting point |
|---|---|
| Loop period | 5 ms |
| Base speed | 30-35 |
| Maximum speed | 60 at first, then raise |
| Minimum moving speed | About 20, measure it for each motor |
| Kp | 4-5 with weights -7 to +7 |
| Ki | 0 |
| Kd | 0, then increase |
| Sensor polarity and order | From your tests |
| Motor swap and inversion | From your tests |
| Left/right trim | 1.0 each |
| Lost-line timeout | 300-500 ms |
| Junction forward distance, as time | Measure it (section 10, step 5) |
| Black-box confirm time | Measure it (section 10, step 3) |
| Maximum attempt time | Set it from your event's limit |

The speeds and gains are safe first guesses, not tested values for this robot.

---

## 9. Competition rules

Your event follows **9.2**. Section 9.1 is only background on the separate, camera-based NXP Cup race.

### 9.1 Official NXP Cup 2026/2027 [R]

Summary only. The rulebook is the authority, and it can be updated.

**Compliance of this robot**

| Rule | This robot |
|---|---|
| NXP-brand MCU or MPU | OK |
| **Optical camera as the primary navigation sensor** | **Not met as built: IR sensors only** |
| Other sensors are allowed in addition | OK as secondary sensors. NXP parts must be used where NXP offers an equivalent |
| Maximum 4 motors and 4 wheels | OK |
| Only wheels may touch the track; any other contact counts as a wheel | 2 wheels + caster = 3 contact points, so within the limit if the caster counts as a wheel. Confirm with the referee |
| Battery maximum 6000 mAh and 13 V | OK (2200 mAh, 8.4 V full) |
| Custom boards need a technical report with a bill of materials | Ask whether the NXPCUP shield counts as custom |

**Software and autonomy**

- The car must be fully autonomous; no remote control.
- No wireless connection during races. It is allowed only in training.
- No computer connection to upload or change the program during race preparation, and no debugging with a computer before the official race.
- Judges may check the software and may reprogram the MCU during inspection.
- Using AI techniques, such as lane detection or adaptive speed, is encouraged within the hardware rules.
- Only students may build and program the car. Teams have 1 to 3 members.

**What this would mean for the code:** on-board switches may be set during preparation, so put speed profiles and modes on the DIP switches. Remove or disable wireless features and make sure the robot works without USB connected.

**Track**

- 55 cm wide, matte white, with a continuous 2 cm black line along **each edge**.
- Crossings at 45 or 90 degrees.
- The layout is kept secret until shortly before the event, so do not hard-code a track.

**Race**

| Item | Value |
|---|---|
| Preparation | 2 minutes |
| Start position | At most 30 cm before the start line |
| Leaving the start | Within 30 s of "Ready"; late adds 2 s |
| Finish | Within 120 s of leaving the start area |
| Attempts | 3, one lap each. The **first completed** time counts, not the best |
| Failed attempt | More than 51% of the wheels off the track, or touching the car |
| Final stop | Within 10 cm before a white 20 x 20 x 20 cm cube, without touching it. 150 bonus points |
| Ranking points | 650, 550, 450, 400, 350, 300, 250, 200, 150, 100 for places 1 to 10 |
| Disqualification | Includes modifying the car after inspection, cheating, or failing inspection |

Because the first completed lap counts, a **reliable first run** is worth more than a risky fast one. Earning the stop bonus also needs a way to detect the cube; this robot has no documented sensor for that.

**Dates:** registration 1 October 2026 to 31 January 2027, qualifiers March-April 2027, finals May 2027. Open to students aged 14 and over; under-18s need an adult coordinator.

### 9.2 Your event: line maze [O]

| Rule | Value | What it means for the code |
|---|---|---|
| Line | One centre line, black on white | Normalize so 1 = black |
| Obstacles | None | No distance sensor needed |
| Start | Wherever you place the robot | No start mark to detect; use a start button |
| End | One big black box | Stop by itself when black lasts much longer than a crossing |
| Attempts | 3: two reading attempts and one final | Explore twice, then drive the best path |
| Leaving the maze | That attempt is lost | Drive slowly and safely while reading |
| Code changes between attempts | Not allowed | One program with all modes inside |
| Project | You must use the provided one | Add your code to `NXP_line_follower`, do not start a new project |

Still worth asking the organizers, because the answers change the code:

- Can the maze contain **loops**? (See section 11.5.)
- Are all junctions at 90 degrees? Are there curves inside the maze?
- How wide is the line, and how big is the black box?
- May you press a button or move a DIP switch between attempts? May you switch the robot off?
- Is there a time limit, and is the final attempt timed?

---

## 10. Coding session plan

Finish each step before starting the next one. Keep every test mode in the program, so you can return to it.

### Step 0: Prepare

- [ ] Import the provided project, build it and run it on the board.
- [ ] Add a start button and a fixed 5 ms control loop.
- [ ] Put all the settings from section 8.8 in one file.
- [ ] Make test tracks with the same line width as the event: a straight line with a black box, a circle, an S-curve, and loose pieces for L, T and + junctions.

**Done when:** the motors stay off until you press the button.

### Step 1: Sensors on black and white

1. Set the sensor height to 3-5 mm.
2. Print the 8 values over USB, always in the order S10 to S17.
3. Put all the sensors over white and write down the values. Repeat over black.
4. Turn **RV1** until every sensor gives one value on white and the other on black. Aim for the middle of the range that works, not the edge.
5. Slide the line from left to right. The active sensor should move from S10 to S17.

| Result | Fix |
|---|---|
| Black gives 1 | Nothing to change |
| Black gives 0 | Invert all the bits once, right after reading |
| The order is reversed | Reverse the bit order once, right after reading |
| One sensor never changes | Check its height, the ribbon and the solder joints |
| All are always 0 or always 1 | Turn RV1, then check the ribbon is in J8 with pin 1 matched |

**Done when:** all 8 sensors are correct 20 times in a row, also in different light.

### Step 2: Wheels

Lift the wheels off the table for parts A and B.

**A. Which wheel, and which direction?** Command `HbridgeSpeed(&g_hbridge, 40, 0)`, then `(0, 40)`.

| Command | Correct result | If it is wrong |
|---|---|---|
| `40, 0` | Only the **right** wheel turns, forward | Left wheel turns: exchange the motors between J11 and J12, or swap the two values in software |
| `0, 40` | Only the **left** wheel turns, forward | Same fix |
| Either | Wheel turns forward | Turns backward: swap that motor's two wires, or change its sign in software |

Switch off before touching any wires. Choose the wires **or** software for each fault, never both.

**B. Smallest working speed.** Increase the speed from 0 for each wheel and write down where it starts to turn. Repeat on the floor, because the robot's weight raises this value.

**C. Is one wheel faster?** Put a mark on each wheel, run both at the same speed for 10 seconds and count the turns.

- `trim for the faster wheel = turns of the slower wheel / turns of the faster wheel`
- The slower wheel keeps 1.0. Example: 40 and 44 turns gives 40 / 44 = 0.91 for the faster wheel.
- Check on the floor over 1-2 m without line following, and adjust until it runs nearly straight. Check again at your real driving speed.

**Done when:** equal commands drive the robot forward and almost straight.

### Step 3: Straight line and stop at the black box

1. Follow the line with **Kp only**, at speed 30-35.
2. Raise Kp until the robot swings slightly, then lower it by about 30%. Add Kd to remove the remaining swing.
3. Add the stop: when all 8 sensors stay black longer than a normal crossing, call `HbridgeBrake`, wait, then set the speeds to 0.

How to choose the time: at 0.3 m/s, crossing a 2 cm line takes about 67 ms, which is 13 loops of 5 ms [C]. Waiting for about 35 loops (175 ms, 5 cm) separates a crossing from a big box. Recalculate with your own speed, line width and box size, and check that the robot still stops **inside** the box.

Test a track with a crossing **before** the box. The robot must drive over the crossing and stop only at the box.

**Done when:** 10 of 10 runs stop in the box, and none stop at a crossing.

### Step 4: Circle and curved line

1. Circle, **both directions**. A circle has no end, so stop with the button or a timer.
2. S-curve, then tighter curves.
3. If the robot leaves the line in curves, lower the base speed first, then raise Kp or Kd.
4. Make it slow down when the error is large and speed up when it is small.
5. Add the recovery from section 8.5.

**Done when:** 10 laps in each direction and 10 S-curves with no line loss.

### Step 5: Single turns

Build and test each movement alone before joining them into a maze.

1. **Forward distance.** Measure from the sensor bar to the wheel axle. When the sensors reach a junction, the robot must still drive this far, so that it rotates over the junction. Find the time this takes at junction speed.
2. **Left and right, 90 degrees.** Rotate until the centre sensors leave the old line, then until they find the new one.
3. **Go back, 180 degrees.** At a dead end, rotate until the centre sensors find the line again.
4. **Forward.** Cross a + junction without turning.
5. **Recognize each junction** from section 11.2 and print or show its type.

**Done when:** every movement works 20 of 20 times, and every junction type is named correctly 20 of 20 times.

### Step 6: Maze, reading attempt

1. Follow the left-hand rule (section 11.3) and record every choice.
2. Stop at the black box, simplify the path and save it.
3. Start on a small maze with one dead end, then make it bigger.
4. Repeat with the right-hand rule.

**Done when:** the recorded path matches the one you worked out by hand, on at least 3 different mazes.

### Step 7: Maze, final attempt

1. Load the saved path and follow it, choice by choice.
2. Only then raise the speed on the straight parts. Slow down for the junctions.
3. Test the fallback: run the final mode with no saved path.

**Done when:** 10 of 10 final runs reach the box with no wrong turn.

### Step 8: Full rehearsal

- [ ] Run all 3 attempts in order, without connecting the computer.
- [ ] Switch the robot off between attempts and check that the path is still there.
- [ ] Ruin reading attempt 1 on purpose. Attempts 2 and 3 must still work.
- [ ] Ruin both reading attempts. The final attempt must still explore and reach the box.
- [ ] Repeat with a fully charged battery and a partly used one.
- [ ] Erase the saved path, then load the final program and do not change it again.

### Common problems

| Symptom | Check first |
|---|---|
| Robot turns away from the line | Sensor order reversed, motors exchanged, or correction sign wrong |
| Motors hum but do not move | Speed is below the smallest working speed |
| Board resets when the motors start | Weak battery, loose wires, or too sudden acceleration |
| Stops at a crossing | Black-box time is too short |
| Drives over the box | Black-box time is too long, or the speed is too high |
| Turns too early or too late at junctions | Forward distance is wrong, often after a speed or battery change |
| Final attempt takes a wrong turn | A junction was missed or counted twice; slow down at junctions |
| Tuning stopped working | Different battery level, or the loop time changed |

---

## 11. Maze algorithm

General guidance [E] applied to your rules.

### 11.1 The four choices

| Letter | Choice | Movement |
|---|---|---|
| L | Left | Forward to the axle, then rotate left 90 degrees |
| S | Forward (straight) | Keep following the line |
| R | Right | Forward to the axle, then rotate right 90 degrees |
| B | Go back | Rotate 180 degrees |

### 11.2 Recognizing a junction

1. When the far-left or far-right sensors see black, slow down to junction speed.
2. While crossing, **remember whether black appeared on the left and on the right**. The robot is never perfectly straight, so one side may appear a little before the other.
3. Drive forward until the side lines have passed, then look again.

| Left seen | Right seen | After moving forward | Type | Choice needed? |
|---|---|---|---|---|
| Yes | No | White | Left corner | No, turn left |
| No | Yes | White | Right corner | No, turn right |
| Yes | No | Line ahead | Left or straight | Yes |
| No | Yes | Line ahead | Right or straight | Yes |
| Yes | Yes | White | T: left or right | Yes |
| Yes | Yes | Line ahead | Crossing | Yes |
| Yes | Yes | **Still all black** | **End box** | Stop |
| No | No | White | Dead end | Go back |

**Record only the places where a choice is needed, and every "go back".** Do not record plain corners. Use the same rule in all 3 attempts, or the final attempt will get out of step.

### 11.3 Choosing a direction while reading

| Attempt | Rule | Order of preference |
|---|---|---|
| Reading 1 | Left-hand | Left, forward, right, back |
| Reading 2 | Right-hand | Right, forward, left, back |

The two rules explore the maze differently, so the second attempt may find a shorter path, or succeed where the first one failed.

### 11.4 Removing dead ends from the path

Every "B" means the choice before it was wrong. Replace each group of three, with B in the middle, by one choice:

| Recorded | Becomes |
|---|---|
| L B L | S |
| L B S | R |
| L B R | B |
| S B L | R |
| S B S | B |
| S B R | L |
| R B L | B |
| R B S | L |
| R B R | S |

The rule behind the table: use L = 270, S = 0, R = 90, B = 180 degrees, add the three, and take the result within 360.

Check after every new letter, and repeat until no B with a letter on both sides is left.

Example: `S L B L R` becomes `S S R`. The robot goes forward, forward, right.

### 11.5 Loops

The left-hand and right-hand rules always find the end only if the maze has **no loops**. With loops, the robot may circle forever or record a longer path than needed. The table in 11.4 removes dead ends, not loops.

- Always set a maximum attempt time, so the robot stops by itself.
- If loops are possible, two opposite rules improve your chances but do not guarantee success. Full loop handling needs a map with positions, which is difficult without wheel encoders.

### 11.6 Keeping the path between attempts

- Save it to the microcontroller's internal **flash** memory, using the SDK flash driver. Keep it in an area the program itself does not use.
- Save only after the robot has **stopped at the box**, with the motors off.
- Store the path, its length, which rule was used, the run time, and a check value that shows the data is valid.
- **A failed attempt must never overwrite a good saved path.**
- If both readings succeed, keep the path with fewer choices. If they are equal, keep the one with the shorter run time.

Suggested modes on the DIP switches (DIP3 always ON):

| DIP1 | DIP2 | Mode |
|---|---|---|
| OFF | OFF | Reading 1, left-hand rule |
| ON | OFF | Reading 2, right-hand rule |
| OFF | ON | Final attempt |
| ON | ON | Sensor and motor tests |

Use DIP4 ON together with the test mode to erase the saved path. If switches may not be moved between attempts, count the attempts in flash instead, and increase the count each time the start button is pressed.

### 11.7 Final attempt

1. Load the saved path.
2. At each junction that needs a choice, take the next letter. At plain corners, just turn.
3. At the black box, stop.
4. **Fallback:** if there is no valid path, if the letter points to an exit that does not exist, or if the letters run out before the box, switch to the left-hand rule and continue.

The path tells the robot what to expect at each junction, so it can drive faster between them. Do not go faster than the speed at which every junction is still recognized.

---

## 12. Datasheet notes

Only the points that matter for this robot.

### DRV8833 motor driver

- Works from 2.7 to 10.8 V, so a full 2S battery (8.4 V) is fine. A 3S battery is not.
- Up to 1.5 A continuous and 2 A peak per bridge, depending on the package. Your shield joins both bridges, which doubles this to 3 A and 4 A.
- On overcurrent it switches the bridge off and retries after about 1.35 ms. A blocked wheel may therefore jerk or pulse instead of stopping completely.
- It also switches off when too hot, at about 160 C, and recovers after cooling.
- Two ways to apply PWM: switching between drive and coast, or between drive and brake. Drive/brake usually gives smoother control at low speed [E]. Check which one the project uses before changing it.
- Inputs accept 3.3 V signals directly.

### LM339 comparator

- The output can only pull low, so it needs a pull-up resistor. The shield has 10 kOhm resistors to 3.3 V, which makes the signal safe for the MCU.
- Output is high when the sensor voltage is above the threshold, low when it is below.
- It reacts in about 1 microsecond, far faster than your 5 ms loop. Slow reactions come from the code, not the comparator.
- The shield has no hysteresis on the comparators [S], so a sensor at the edge of the line can flicker between 0 and 1. Filter this in software.

### FRDM-MCXN947

- Up to 150 MHz, 2 MB flash and 512 KB RAM, which is much more than a maze path needs.
- The 2 MB flash is split into two banks, which helps keep saved data apart from the program.
- The CPU runs only as fast as the project's clock setup allows (section 4.3).
