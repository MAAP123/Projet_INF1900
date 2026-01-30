#include "act/buzzer.hpp"
#include "act/drive.hpp"
#include "act/led.hpp"
#include "act/pwm_hw.hpp"
#include "board/pins_atmega324pa.hpp"
#include "control/followLine.hpp"
#include "control/pid.hpp"
#include "core/clock.hpp"
#include "core/gpio.hpp"
#include "io/memoire_24.h"
#include "io/uart.hpp"
#include "sens/button.hpp"
#include "sens/infraredDetector.hpp"
#include "sens/makerLine.hpp"
#include "util/symbol.hpp"
#include <avr/io.h>
#include <stdlib.h>
#include <util/delay.h>

constexpr uint8_t kFollowSpeed = 100;
constexpr uint8_t kMaxTurnSpeed = 150;
constexpr uint8_t kScanSpeed = 100;
constexpr uint8_t kRotationSpeed = 120;
constexpr uint8_t kPoleApproachSpeed = 90;
constexpr uint8_t kMaxPwmValue = 255;

constexpr uint16_t kMainLoopPeriodMs = 10;
constexpr uint16_t kStartupDurationMs = 2000;
constexpr uint16_t kGapForwardSearchDurationMs = 850;
constexpr uint16_t kLeftScanDurationMs = 1200;
constexpr uint16_t kRightScanDurationMs = 2400;
constexpr uint16_t kIgnoreRectangleDurationMs = 250;
constexpr uint16_t kDiodePoleInitialPauseMs = 1000;
constexpr uint16_t kShortForwardKickMs = 20;
constexpr uint16_t kPiezoPolePauseMs = 1500;
constexpr uint16_t kSwitchPolePauseMs = 1500;
constexpr uint16_t kSwitchPolePostRotateWaitMs = 2000;
constexpr uint16_t kPostObstacleWaitMs = 2000;
constexpr uint16_t kUnknownSymbolStopMs = 50;
constexpr uint16_t kPostSwitchFollowDurationMs = 1000;
constexpr uint16_t kReportBlinkHalfPeriodMs = 250;
constexpr uint32_t kIrPathClearTimeoutCycles = 40000UL;

constexpr uint16_t kStartupIterations =
    kStartupDurationMs / kMainLoopPeriodMs;
constexpr uint16_t kGapForwardIterations =
    kGapForwardSearchDurationMs / kMainLoopPeriodMs;
constexpr uint16_t kLeftScanIterations =
    kLeftScanDurationMs / kMainLoopPeriodMs;
constexpr uint16_t kRightScanIterations =
    kRightScanDurationMs / kMainLoopPeriodMs;
constexpr uint16_t kPostSwitchFollowIterations =
    kPostSwitchFollowDurationMs / kMainLoopPeriodMs;
constexpr uint8_t kReportBlinkIterations =
    kReportBlinkHalfPeriodMs / kMainLoopPeriodMs;

// --- EEPROM Mapping ---
constexpr uint16_t kPath1EepromAddress = 0x0000;
constexpr uint16_t kPath2EepromAddress = 0x0001;
constexpr uint16_t kPath3EepromAddress = 0x0002;

constexpr uint8_t kVisitedMask = 0x80;
constexpr uint8_t kDirectionMask = 0x40;
constexpr uint8_t kPartialMask = 0x20;
constexpr uint8_t kPoleMaskBits = 0x18;
constexpr uint8_t kPathIdMask = 0x07;
constexpr uint8_t kPoleMaskShift = 3;
constexpr uint8_t kPole1BitMask = 0x01;
constexpr uint8_t kPole2BitMask = 0x02;
constexpr uint8_t kDirectionBitPos = 6;
constexpr uint8_t kPartialBitPos = 5;

// Path IDs
constexpr uint8_t kPathId1 = 1;
constexpr uint8_t kPathId2 = 2;
constexpr uint8_t kPathId3 = 3;

// Divers
constexpr uint8_t kSymbolHistorySize = 4;
constexpr uint8_t kUtoaBufferSize = 10;
constexpr uint8_t kPercentMax = 100;
constexpr uint8_t kPathDrawingMiddleRowIndex = 2;
constexpr uint8_t kPathDrawingRowCount = 5;
constexpr uint8_t kNoLineMask = 0x00;
constexpr uint16_t kUartBaudRate = 2400;
constexpr uint8_t kPwmTimerTop = 255;
constexpr uint8_t kPwmTimerPrescaler = 64;

using namespace symbol;

uint8_t identifyPath(const Symbol *history,
                     uint8_t symbolCount,
                     bool sawPole1,
                     bool sawPole2)
{
  uint8_t pathId = 0;
  uint8_t direction = 0;
  uint8_t poleMask = 0;
  uint8_t isPartial = 0;

  if (symbolCount >= 2)
  {
    Symbol s1 = history[0];
    Symbol s2 = history[1];
    Symbol s3 = (symbolCount >= 3) ? history[2] : Symbol::NONE;

    bool s1IsSwitch = (s1 == Symbol::SWITCH_LEFT || s1 == Symbol::SWITCH_RIGHT);
    bool s2IsSwitch = (s2 == Symbol::SWITCH_LEFT || s2 == Symbol::SWITCH_RIGHT);
    bool s3IsSwitch = (s3 == Symbol::SWITCH_LEFT || s3 == Symbol::SWITCH_RIGHT);

    if (s1IsSwitch && s2 == Symbol::TRIANGLE)
    {
      pathId = kPathId1;
      direction = 0;
      if (sawPole1)
      {
        poleMask |= kPole1BitMask;
      }
    }
    else if (s1 == Symbol::TRIANGLE && s2IsSwitch)
    {
      pathId = kPathId1;
      direction = 1;
      if (sawPole1)
      {
        poleMask |= kPole1BitMask;
      }
    }
    else if (s1 == Symbol::CIRCLE && s2 == Symbol::TRIANGLE &&
             s3 == Symbol::RECTANGLE)
    {
      pathId = kPathId2;
      direction = 0;
      if (sawPole1)
      {
        poleMask |= kPole1BitMask;
      }
      if (sawPole2)
      {
        poleMask |= kPole2BitMask;
      }
    }
    else if (s1 == Symbol::RECTANGLE && s2 == Symbol::TRIANGLE &&
             s3 == Symbol::CIRCLE)
    {
      pathId = kPathId2;
      direction = 1;
      if (sawPole1)
      {
        poleMask |= kPole2BitMask;
      }
      if (sawPole2)
      {
        poleMask |= kPole1BitMask;
      }
    }
    else if (s1 == Symbol::TRIANGLE && s2 == Symbol::RECTANGLE)
    {
      pathId = kPathId2;
      direction = 0;
      isPartial = 1;
      if (sawPole1)
      {
        poleMask |= kPole2BitMask;
      }
    }
    else if (s1 == Symbol::TRIANGLE && s2 == Symbol::CIRCLE)
    {
      pathId = kPathId2;
      direction = 1;
      isPartial = 1;
      if (sawPole1)
      {
        poleMask |= kPole1BitMask;
      }
    }
    else if (s1 == Symbol::RECTANGLE && s2 == Symbol::CIRCLE && s3IsSwitch)
    {
      pathId = kPathId3;
      direction = 0;
      if (sawPole1)
      {
        poleMask |= kPole1BitMask;
      }
      if (sawPole2)
      {
        poleMask |= kPole2BitMask;
      }
    }
    else if (s1IsSwitch && s2 == Symbol::CIRCLE && s3 == Symbol::RECTANGLE)
    {
      pathId = kPathId3;
      direction = 1;
      if (sawPole1)
      {
        poleMask |= kPole2BitMask;
      }
      if (sawPole2)
      {
        poleMask |= kPole1BitMask;
      }
    }
    else if (s1 == Symbol::CIRCLE && s2IsSwitch)
    {
      pathId = kPathId3;
      direction = 0;
      isPartial = 1;
      if (sawPole1)
      {
        poleMask |= kPole2BitMask;
      }
    }
    else if (s1 == Symbol::CIRCLE && s2 == Symbol::RECTANGLE)
    {
      pathId = kPathId3;
      direction = 1;
      isPartial = 1;
      if (sawPole1)
      {
        poleMask |= kPole1BitMask;
      }
    }
  }

  uint8_t encoded = kVisitedMask;
  encoded |= static_cast<uint8_t>(direction << kDirectionBitPos);
  encoded |= static_cast<uint8_t>(isPartial << kPartialBitPos);
  encoded |= static_cast<uint8_t>((poleMask & 0x03) << kPoleMaskShift);
  encoded |= static_cast<uint8_t>(pathId & kPathIdMask);
  return encoded;
}

void printSymbolRow(Symbol symbol, int row)
{
  switch (symbol)
  {
  case Symbol::RECTANGLE:
    switch (row)
    {
    case 0:
      uart::puts(" ┌──┐  ");
      break;
    case 1:
      uart::puts("││  ││ ");
      break;
    case 2:
      uart::puts("││  ││ ");
      break;
    case 3:
      uart::puts("││  ││ ");
      break;
    case 4:
      uart::puts(" └──┘  ");
      break;
    default:
      uart::puts("       ");
      break;
    }
    break;

  case Symbol::TRIANGLE:
    switch (row)
    {
    case 0:
      uart::puts("       ");
      break;
    case 1:
      uart::puts("│\\ │   ");
      break;
    case 2:
      uart::puts("│ \\│   ");
      break;
    case 3:
      uart::puts("│ //│   ");
      break;
    case 4:
      uart::puts("│// │   ");
      break;
    default:
      uart::puts("       ");
      break;
    }
    break;

  case Symbol::CIRCLE:
    switch (row)
    {
    case 0:
      uart::puts("  ──   ");
      break;
    case 1:
      uart::puts(" /  \\  ");
      break;
    case 2:
      uart::puts("(    )");
      break;
    case 3:
      uart::puts(" \\  /");
      break;
    case 4:
      uart::puts("  ──   ");
      break;
    default:
      uart::puts("       ");
      break;
    }
    break;

  case Symbol::SWITCH_LEFT:
  case Symbol::SWITCH_RIGHT:
    switch (row)
    {
    case 0:
      uart::puts("   ╱   ");
      break;
    case 1:
      uart::puts("  ╱    ");
      break;
    case 2:
      uart::puts("─╱     ");
      break;
    case 3:
      uart::puts("       ");
      break;
    case 4:
      uart::puts("       ");
      break;
    default:
      uart::puts("       ");
      break;
    }
    break;

  default:
    uart::puts("       ");
    break;
  }
}

void printGapRow(int row, bool hasPole, bool hasArrow, bool arrowDir)
{
  if (row == kPathDrawingMiddleRowIndex)
  {
    uart::puts("──");
    if (hasArrow)
    {
      uart::puts(arrowDir ? "<<<" : ">>>");
    }
    else if (hasPole)
    {
      uart::puts("(0)");
    }
    else
    {
      uart::puts("───");
    }
    uart::puts("──");
  }
  else
  {
    uart::puts("       ");
  }
}

void printPathReport(uint8_t pathId,
                     uint8_t direction,
                     bool visited,
                     uint8_t poleMask,
                     bool isPartial)
{

  bool showStartAt0 = visited && (direction == 0) && !isPartial;
  bool showStartAt1 = visited && (direction == 0) && isPartial;
  bool showStartAt3 = visited && (direction == 1) && !isPartial;
  bool showStartAt2 = visited && (direction == 1) && isPartial;

  Symbol sym1 = Symbol::NONE;
  Symbol sym2 = Symbol::NONE;
  Symbol sym3 = Symbol::NONE;

  switch (pathId)
  {
  case kPathId1:
    sym1 = Symbol::RECTANGLE;
    sym2 = Symbol::SWITCH_LEFT;
    sym3 = Symbol::TRIANGLE;
    break;

  case kPathId2:
    sym1 = Symbol::CIRCLE;
    sym2 = Symbol::TRIANGLE;
    sym3 = Symbol::RECTANGLE;
    break;

  case kPathId3:
    sym1 = Symbol::RECTANGLE;
    sym2 = Symbol::CIRCLE;
    sym3 = Symbol::SWITCH_LEFT;
    break;

  default:
    break;
  }

  for (int row = 0; row < kPathDrawingRowCount; row++)
  {

    if (row == kPathDrawingMiddleRowIndex)
    {
      if (showStartAt0)
      {
        uart::puts(">>>");
      }
      else
      {
        uart::puts("   ");
      }
      uart::puts("──");
    }
    else
    {
      uart::puts("     ");
    }

    printSymbolRow(sym1, row);

    bool hasPole1 = (poleMask & kPole1BitMask);
    bool arrowGap1 = showStartAt1;
    printGapRow(row, hasPole1, arrowGap1, false);

    printSymbolRow(sym2, row);

    bool hasPole2 = (poleMask & kPole2BitMask);
    bool arrowGap2 = showStartAt2;
    printGapRow(row, hasPole2, arrowGap2, true);

    printSymbolRow(sym3, row);

    if (row == kPathDrawingMiddleRowIndex)
    {
      uart::puts("──");
      if (showStartAt3)
      {
        uart::puts("<<<");
      }
      else
      {
        uart::puts("   ");
      }
    }
    else
    {
      uart::puts("     ");
    }

    uart::puts("\r\n");
  }

  uart::puts("\r\n");
}

void generateFullReport()
{
  Memoire24CXXX eeprom;
  uint8_t raw1 = 0;
  uint8_t raw2 = 0;
  uint8_t raw3 = 0;

  eeprom.lecture(kPath1EepromAddress, &raw1);
  eeprom.lecture(kPath2EepromAddress, &raw2);
  eeprom.lecture(kPath3EepromAddress, &raw3);

  bool visited1 = (raw1 & kVisitedMask);
  bool visited2 = (raw2 & kVisitedMask);
  bool visited3 = (raw3 & kVisitedMask);

  uint8_t direction1 = (raw1 & kDirectionMask) ? 1 : 0;
  uint8_t direction2 = (raw2 & kDirectionMask) ? 1 : 0;
  uint8_t direction3 = (raw3 & kDirectionMask) ? 1 : 0;

  bool partial1 = (raw1 & kPartialMask);
  bool partial2 = (raw2 & kPartialMask);
  bool partial3 = (raw3 & kPartialMask);

  uint8_t poleMask1 = (raw1 & kPoleMaskBits) >> kPoleMaskShift;
  uint8_t poleMask2 = (raw2 & kPoleMaskBits) >> kPoleMaskShift;
  uint8_t poleMask3 = (raw3 & kPoleMaskBits) >> kPoleMaskShift;

  uart::puts("\r\n\r\n=========================\r\n");
  uart::puts("   RAPPORT DE PARCOURS   \r\n");
  uart::puts(" Robot : Robot d'Enfer   \r\n");
  uart::puts(" Equipe: 5355            \r\n");
  uart::puts("=========================\r\n\r\n");

  printPathReport(kPathId1, direction1, visited1, poleMask1, partial1);
  printPathReport(kPathId2, direction2, visited2, poleMask2, partial2);
  printPathReport(kPathId3, direction3, visited3, poleMask3, partial3);

  uart::puts("--- Fin du rapport ---\r\n");
}

void diodePoleReaction(ir_detector::InfraredDetector &ir,
                       led::LedBiFade &ledFade,
                       drive::DifferentialDrive &robot,
                       line_sensor::DigitalMakerLine &lineSensor,
                       pid::Controller &pidCtrl,
                       bool &poleDetected)
{
  bool sawPole = false;
  while (true)
  {
    ir.sample();
    if (ir.isAtTenInches())
    {
      sawPole = true;
      break;
    }
    if (lineSensor.readMask() == kNoLineMask)
    {
      break;
    }

    line_follow::suivreLignePID(lineSensor.readMask(),
                                robot,
                                pidCtrl,
                                kPoleApproachSpeed,
                                kMaxTurnSpeed);
    clk::ms(kMainLoopPeriodMs);
  }

  if (sawPole)
  {
    poleDetected = true;
    robot.stop();
    clk::ms(kDiodePoleInitialPauseMs);

    robot.moveForward(kMaxPwmValue);
    clk::ms(kShortForwardKickMs);

    while (!ir.isAtFourInches())
    {
      ir.sample();
      uint8_t pct = ir.progressTenToFourPct();
      uint8_t mix =
          static_cast<uint8_t>((static_cast<uint16_t>(pct) * kMaxPwmValue) /
                               kPercentMax);
      ledFade.setMix(mix);

      line_follow::suivreLignePID(lineSensor.readMask(),
                                  robot,
                                  pidCtrl,
                                  kPoleApproachSpeed,
                                  kMaxTurnSpeed);
      clk::ms(kMainLoopPeriodMs);
    }

    robot.stop();
    ir.waitingForPathClear(kIrPathClearTimeoutCycles);
    ledFade.turnOff();
    clk::ms(kPostObstacleWaitMs);
  }
}

void motorPoleReaction(ir_detector::InfraredDetector &ir,
                       drive::DifferentialDrive &robot,
                       line_sensor::DigitalMakerLine &lineSensor,
                       pid::Controller &pidCtrl,
                       bool &poleDetected)
{
  bool sawPole = false;
  while (true)
  {
    ir.sample();
    if (ir.isAtFourInches())
    {
      sawPole = true;
      break;
    }

    if (lineSensor.readMask() == kNoLineMask)
    {
      break;
    }

    line_follow::suivreLignePID(lineSensor.readMask(),
                                robot,
                                pidCtrl,
                                kPoleApproachSpeed,
                                kMaxTurnSpeed);
    clk::ms(kMainLoopPeriodMs);
  }

  if (sawPole)
  {
    poleDetected = true;
    robot.avoidPole(kPoleApproachSpeed, lineSensor);
  }
}

void piezoPoleReaction(ir_detector::InfraredDetector &ir,
                       drive::DifferentialDrive &robot,
                       line_sensor::DigitalMakerLine &lineSensor,
                       pid::Controller &pidCtrl,
                       bool &poleDetected)
{
  bool sawPole = false;
  while (true)
  {
    ir.sample();
    if (ir.isAtFourInches())
    {
      sawPole = true;
      break;
    }
    if (lineSensor.readMask() == kNoLineMask)
    {
      break;
    }

    line_follow::suivreLignePID(lineSensor.readMask(),
                                robot,
                                pidCtrl,
                                kPoleApproachSpeed,
                                kMaxTurnSpeed);
    clk::ms(kMainLoopPeriodMs);
  }

  if (sawPole)
  {
    poleDetected = true;
    robot.stop();
    clk::ms(kPiezoPolePauseMs);
    buzzer::piezoSymbolRoutineWhenObstacle(ir);
  }
}

void switchPoleReaction(ir_detector::InfraredDetector &ir,
                        drive::DifferentialDrive &robot,
                        line_sensor::DigitalMakerLine &lineSensor,
                        pid::Controller &pidCtrl,
                        bool &poleDetected)
{
  bool sawPole = false;
  while (true)
  {
    ir.sample();
    if (ir.isAtFourInches())
    {
      sawPole = true;
      break;
    }
    if (lineSensor.readMask() == kNoLineMask)
    {
      break;
    }

    line_follow::suivreLignePID(lineSensor.readMask(),
                                robot,
                                pidCtrl,
                                kPoleApproachSpeed,
                                kMaxTurnSpeed);
    clk::ms(kMainLoopPeriodMs);
  }

  if (sawPole)
  {
    poleDetected = true;
    robot.stop();
    clk::ms(kSwitchPolePauseMs);

    while (true)
    {
      robot.switchChoregraphy(kRotationSpeed, lineSensor);
      robot.stop();

      button::Button::interruptTriggered = false;
      while (!button::Button::interruptTriggered)
      {
        clk::ms(kMainLoopPeriodMs);
      }
      button::Button::interruptTriggered = false;

      clk::ms(kSwitchPolePostRotateWaitMs);

      ir.sample();
      if (!ir.isAtFourInches())
      {
        robot.moveForward(kMaxPwmValue);
        clk::ms(kMainLoopPeriodMs);
        break;
      }
    }
  }
}

int main()
{
  uart::init(kUartBaudRate);
  buzzer::init();
  Memoire24CXXX eeprom;

  led::LedBiFade ledFade =
      led::makeLedBiFade(board::pwm::OC2B, board::pwm::OC2A);
  ledFade.init();

  pwm_hw::initFastPWM(board::pwm::PWM_LEFT, kPwmTimerTop, kPwmTimerPrescaler);
  pwm_hw::initFastPWM(board::pwm::PWM_RIGHT, kPwmTimerTop, kPwmTimerPrescaler);

  drive::DifferentialDrive robot(
      gpio::make(board::MOTOR_PORT, board::L_DIR),
      board::pwm::PWM_LEFT,
      gpio::make(board::MOTOR_PORT, board::R_DIR),
      board::pwm::PWM_RIGHT);

  line_sensor::DigitalMakerLine lineSensor(
      gpio::make(gpio::Port::C, 2),
      gpio::make(gpio::Port::C, 3),
      gpio::make(gpio::Port::C, 4),
      gpio::make(gpio::Port::C, 5),
      gpio::make(gpio::Port::C, 6));

  ir_detector::InfraredDetector infraredSensor;

  button::Button userButton(
      gpio::make(board::user_button::PORT, board::user_button::PIN));
  userButton.enableInterrupt(button::InterruptMode::RISING_EDGE);

  pid::Controller pidCtrl;
  pidCtrl.Kp = pid::q(0.2);
  pidCtrl.Ki = pid::q(0.0);
  pidCtrl.Kd = pid::q(0.05);

  SymbolDetector symbolDetector;
  symbolDetector.setScanSpeed(kScanSpeed);
  symbolDetector.setCountDelay(20);

  ledFade.turnGreenOn();
  bool reportMode = false;

  for (uint16_t i = 0; i < kStartupIterations; ++i)
  {
    if (button::Button::interruptTriggered)
    {
      button::Button::interruptTriggered = false;
      reportMode = true;
      break;
    }
    clk::ms(kMainLoopPeriodMs);
  }
  ledFade.turnOff();

  if (reportMode)
  {
    generateFullReport();
    while (true)
    {
    }
  }

  Symbol symbolHistory[kSymbolHistorySize] = {
      Symbol::NONE, Symbol::NONE, Symbol::NONE, Symbol::NONE};
  uint8_t symbolCount = 0;

  bool poleDetected1 = false;
  bool poleDetected2 = false;

  State lastState = State::FOLLOW_LINE;

  robot.moveForward(kMaxPwmValue);
  clk::ms(kShortForwardKickMs);

  while (true)
  {
    uint8_t mask = lineSensor.readMask();

    State currentState = symbolDetector.getState();
    if (currentState != lastState)
    {
      lastState = currentState;
    }

    if (symbolDetector.isScanning())
    {
      Symbol result = symbolDetector.update(lineSensor,
                                            robot,
                                            pidCtrl,
                                            kFollowSpeed,
                                            kMaxTurnSpeed);

      if (result != Symbol::NONE)
      {

        if (symbolCount < kSymbolHistorySize)
        {
          symbolHistory[symbolCount] = result;
          ++symbolCount;
        }

        bool currentPoleDetected = false;

        switch (result)
        {
        case Symbol::TRIANGLE:
          diodePoleReaction(infraredSensor,
                            ledFade,
                            robot,
                            lineSensor,
                            pidCtrl,
                            currentPoleDetected);
          break;
        case Symbol::CIRCLE:
          motorPoleReaction(infraredSensor,
                            robot,
                            lineSensor,
                            pidCtrl,
                            currentPoleDetected);
          break;
        case Symbol::RECTANGLE:
          robot.moveForward(kScanSpeed);
          clk::ms(kIgnoreRectangleDurationMs);
          piezoPoleReaction(infraredSensor,
                            robot,
                            lineSensor,
                            pidCtrl,
                            currentPoleDetected);
          break;
        case Symbol::SWITCH_LEFT:
        case Symbol::SWITCH_RIGHT:
          switchPoleReaction(infraredSensor,
                             robot,
                             lineSensor,
                             pidCtrl,
                             currentPoleDetected);
          break;
        default:
          robot.stop();
          clk::ms(kUnknownSymbolStopMs);
          robot.moveForward(kMaxPwmValue);
          clk::ms(kUnknownSymbolStopMs);
          break;
        }

        if (currentPoleDetected)
        {
          if (symbolCount == 1)
          {
            poleDetected1 = true;
          }
          else if (symbolCount == 2)
          {
            poleDetected2 = true;
          }
        }
      }
    }
    else if (mask == kNoLineMask)
    {
      bool found = false;
      robot.moveForward(kScanSpeed);
      for (uint16_t i = 0; i < kGapForwardIterations; ++i)
      {
        if (lineSensor.readMask() != kNoLineMask)
        {
          found = true;
          break;
        }
        clk::ms(kMainLoopPeriodMs);
      }
      robot.stop();

      if (found)
      {
        continue;
      }

      robot.turnLeft(kRotationSpeed);
      for (uint16_t i = 0; i < kLeftScanIterations; ++i)
      {
        if (lineSensor.readMask() != kNoLineMask)
        {
          found = true;
          break;
        }
        clk::ms(kMainLoopPeriodMs);
      }

      if (found)
      {

        if (symbolCount < kSymbolHistorySize)
        {
          symbolHistory[symbolCount] = Symbol::SWITCH_LEFT;
          ++symbolCount;
        }

        for (uint16_t k = 0; k < kPostSwitchFollowIterations; ++k)
        {
          line_follow::suivreLignePID(lineSensor.readMask(),
                                      robot,
                                      pidCtrl,
                                      kFollowSpeed,
                                      kMaxTurnSpeed);
          clk::ms(kMainLoopPeriodMs);
        }

        bool currentPoleDetected = false;
        switchPoleReaction(infraredSensor,
                           robot,
                           lineSensor,
                           pidCtrl,
                           currentPoleDetected);
        if (currentPoleDetected)
        {
          if (symbolCount == 1)
          {
            poleDetected1 = true;
          }
          else if (symbolCount == 2)
          {
            poleDetected2 = true;
          }
        }
        continue;
      }

      robot.turnRight(kRotationSpeed);
      for (uint16_t i = 0; i < kRightScanIterations; ++i)
      {
        if (lineSensor.readMask() != kNoLineMask)
        {
          found = true;
          break;
        }
        clk::ms(kMainLoopPeriodMs);
      }

      if (found)
      {

        if (symbolCount < kSymbolHistorySize)
        {
          symbolHistory[symbolCount] = Symbol::SWITCH_RIGHT;
          ++symbolCount;
        }

        for (uint16_t k = 0; k < kPostSwitchFollowIterations; ++k)
        {
          line_follow::suivreLignePID(lineSensor.readMask(),
                                      robot,
                                      pidCtrl,
                                      kFollowSpeed,
                                      kMaxTurnSpeed);
          clk::ms(kMainLoopPeriodMs);
        }

        bool currentPoleDetected = false;
        switchPoleReaction(infraredSensor,
                           robot,
                           lineSensor,
                           pidCtrl,
                           currentPoleDetected);
        if (currentPoleDetected)
        {
          if (symbolCount == 1)
          {
            poleDetected1 = true;
          }
          else if (symbolCount == 2)
          {
            poleDetected2 = true;
          }
        }
        continue;
      }

      robot.turnLeft(kRotationSpeed);
      clk::ms(kLeftScanDurationMs);
      robot.stop();
      ledFade.turnOff();

      button::Button::interruptTriggered = false;
      while (!button::Button::interruptTriggered)
      {
        ledFade.turnRedOn();
        for (uint8_t k = 0; k < kReportBlinkIterations; ++k)
        {
          if (button::Button::interruptTriggered)
          {
            break;
          }
          clk::ms(kMainLoopPeriodMs);
        }
        if (button::Button::interruptTriggered)
        {
          break;
        }

        ledFade.turnGreenOn();
        for (uint8_t k = 0; k < kReportBlinkIterations; ++k)
        {
          if (button::Button::interruptTriggered)
          {
            break;
          }
          clk::ms(kMainLoopPeriodMs);
        }
      }

      ledFade.turnGreenOn();

      uint16_t addressToWrite = 0xFFFF;

      uint8_t encodedValue =
          identifyPath(symbolHistory,
                       symbolCount,
                       poleDetected1,
                       poleDetected2);

      uint8_t pathId = encodedValue & kPathIdMask;

      if (pathId == kPathId1)
      {
        addressToWrite = kPath1EepromAddress;
      }
      else if (pathId == kPathId2)
      {
        addressToWrite = kPath2EepromAddress;
      }
      else if (pathId == kPathId3)
      {
        addressToWrite = kPath3EepromAddress;
      }

      if (addressToWrite != 0xFFFF)
      {
        eeprom.ecriture(addressToWrite, encodedValue);
      }

      while (true)
      {
      }
    }
    else
    {
      symbolDetector.update(lineSensor,
                            robot,
                            pidCtrl,
                            kFollowSpeed,
                            kMaxTurnSpeed);
    }
  }

  return 0;
}
