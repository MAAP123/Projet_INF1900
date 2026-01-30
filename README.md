# 🤖 Robot d'Enfer - Embedded Library

**École Polytechnique de Montréal** - INF1900 

**Team:** Arij Aboutajeddine • Jean Paul Ardo • Mouhammad Al Amine Pouye • Fatima Chourifi

---

## 📚 Library Architecture

Modular C++ library for ATmega324PA organized in abstraction layers.

### Layered Structure

```
Application (main.cpp)
    ↓
Control (PID, line following)
    ↓
Drivers (motors, sensors, LEDs)
    ↓
HAL (GPIO, PWM, UART, ADC, I²C)
```

---

## 🗂️ Modules

### **Core** - Hardware Abstraction
- **`gpio`** - Pin control (read, write, mode)
- **`clock`** - Precise delays (ms, µs)
- **`timer`** - Timer0/1/2 configuration

### **Act** - Actuators
- **`pwm_hw`** - Hardware PWM (6 channels)
- **`pwm_soft`** - Software PWM
- **`hbridge`** - DC motor (2-wire: DIR + PWM, **no ENABLE**)
- **`drive`** - Differential drive (forward, turn, choreography)
- **`led`** - Bi-color LED (solid + PWM fade)
- **`buzzer`** - Piezo (Timer2 CTC toggle)

### **Sens** - Sensors
- **`makerLine`** - 5 digital line sensors
- **`capteurDistance`** - Analog IR (Sharp GP2Y0A21YK)
- **`button`** - Button with debounce and interrupt

### **Control** - Algorithms
- **`pid`** - PID controller (Q8.8 fixed-point)
- **`followLine`** - Line following algorithm

### **IO** - Communication
- **`uart`** - Serial UART (2400 baud)
- **`can`** - 10-bit ADC
- **`memoire_24`** - I²C EEPROM (24LC256)

### **Util** - Utilities
- **`symbole`** - Symbol detection (FSM)
- **`debug`** - Debug macros
- **`fsm`** - State machine template


---

## 🛠️ Hardware Configuration

| Device | Pins | Interface |
|--------|------|-----------|
| Left Motor | PB5 (DIR), PB4 (PWM) | H-Bridge |
| Right Motor | PB2 (DIR), PB3 (PWM) | H-Bridge |
| Line Sensors | PC2-PC6 | Digital 5x |
| IR Sensor | PA6 | ADC6 |
| Bi-color LED | PA0/PA1 | PWM |
| Buzzer | PD7 | Timer2 |
| Button | PD2 | INT0 |
| EEPROM | PC0/PC1 | I²C |
| UART | PD0/PD1 | Serial |

---

## 🚀 Usage

### Complete Example
```cpp
#include "act/drive.hpp"
#include "sens/makerLine.hpp"
#include "control/pid.hpp"

int main() {
    // Initialize motors
    pwm_hw::initFastPWM(board::pwm::PWM_LEFT, 255, 64);
    drive::DifferentialDrive robot(
        gpio::make(board::MOTOR_PORT, board::L_DIR), 
        board::pwm::PWM_LEFT,
        gpio::make(board::MOTOR_PORT, board::R_DIR), 
        board::pwm::PWM_RIGHT
    );
    
    // Sensors
    line_sensor::DigitalMakerLine line(/*...*/);
    
    // PID
    pid::Controller pid;
    pid.Kp = pid::q(0.2);
    
    // Main loop
    while(true) {
        uint8_t mask = line.readMask();
        line_follow::suivreLignePID(mask, robot, pid, 100, 150);
    }
}
```