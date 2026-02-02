#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>

// LCD Configuration
LiquidCrystal_I2C lcd(0x27, 16, 2);

// MQ-135 Pin Configuration
#define MQ_PIN 34

// MQ-135 Calibration Constants
#define RL_VALUE 10.0
#define RO_CLEAN_AIR_FACTOR 3.59

// Sampling Configuration
#define CALIBRATION_SAMPLE_TIMES 100
#define CALIBRATION_SAMPLE_INTERVAL 500
#define READ_SAMPLE_TIMES 10
#define READ_SAMPLE_INTERVAL 100

// Thresholds based on CO2 standards (ppm)
#define EXCELLENT_THRESHOLD 600
#define GOOD_THRESHOLD 1000
#define FAIR_THRESHOLD 1500
#define POOR_THRESHOLD 2000

// Error codes
#define ERROR_NONE 0
#define ERROR_CALIBRATION_FAILED 1
#define ERROR_SENSOR_DISCONNECTED 2
#define ERROR_INVALID_READING 3

// Global Variables
float Ro = 10.0;
int lastError = ERROR_NONE;
unsigned long lastCalibrationTime = 0;
// 6 hours (recommended for indoor monitoring)
// const unsigned long RECALIBRATION_INTERVAL = 21600000;
const unsigned long RECALIBRATION_INTERVAL = 86400000; // 24 hours
bool inCalibrationMode = false;

/******************** Error Handling ********************/
void handleError(int errorCode, String message) {
  lastError = errorCode;
  Serial.print("ERROR: ");
  Serial.println(message);
  
  // FIX: Clear entire LCD and display error
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("ERROR!");
  lcd.setCursor(0, 1);
  // Truncate message if too long
  if (message.length() > 16) {
    message = message.substring(0, 16);
  }
  lcd.print(message);
  delay(3000);
  
  // FIX: Restore header after error display
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Air Quality:");
}

/******************** ADC Reading with Filtering ********************/
int readFilteredADC(int pin) {
  const int samples = 10;
  long sum = 0;
  int validSamples = 0;
  
  for (int i = 0; i < samples; i++) {
    int reading = analogRead(pin);
    // Filter out obvious bad readings
    if (reading > 50 && reading < 4000) {
      sum += reading;
      validSamples++;
    }
    delay(10);
  }
  
  if (validSamples < 5) {
    handleError(ERROR_INVALID_READING, "Bad ADC readings");
    return -1;
  }
  
  return sum / validSamples;
}

/******************** Resistance Calculation ********************/
float MQResistanceCalculation(int raw_adc) {
  if (raw_adc <= 0 || raw_adc >= 4095) {
    return -1;
  }
  
  float resistance = ((float)RL_VALUE * (4095.0 - raw_adc) / (raw_adc + 0.1));
  
  // Sanity check
  if (resistance < 0.1 || resistance > 1000) {
    return -1;
  }
  
  return resistance;
}

/******************** Calibration Function ********************/
float MQCalibration(int mq_pin) {
  inCalibrationMode = true;
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Calibrating...");
  
  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║    CALIBRATION MODE STARTED       ║");
  Serial.println("╚════════════════════════════════════╝");
  Serial.println("Ensure sensor is in CLEAN, OUTDOOR air");
  Serial.println("This will take several minutes...");
  
  // Extended warm-up
  for (int i = 60; i > 0; i--) {
    lcd.setCursor(0, 1);
    lcd.print("Warming: ");
    lcd.print(i);
    lcd.print("s  ");
    Serial.print("Warming up: ");
    Serial.print(i);
    Serial.println(" seconds remaining");
    delay(1000);
  }
  
  float sum = 0;
  int validReadings = 0;
  
  Serial.println("\nTaking calibration samples...");
  
  // Take multiple samples with validation
  for (int i = 0; i < CALIBRATION_SAMPLE_TIMES; i++) {
    int adc = readFilteredADC(mq_pin);
    if (adc < 0) continue;
    
    float resistance = MQResistanceCalculation(adc);
    
    if (resistance > 0) {
      sum += resistance;
      validReadings++;
      
      // Progress indicator
      if (i % 10 == 0) {
        lcd.setCursor(0, 1);
        lcd.print("Progress: ");
        lcd.print((i * 100) / CALIBRATION_SAMPLE_TIMES);
        lcd.print("%  ");
        Serial.print("Progress: ");
        Serial.print((i * 100) / CALIBRATION_SAMPLE_TIMES);
        Serial.println("%");
      }
    }
    
    delay(CALIBRATION_SAMPLE_INTERVAL);
  }
  
  if (validReadings < CALIBRATION_SAMPLE_TIMES * 0.8) {
    handleError(ERROR_CALIBRATION_FAILED, "Calibration fail");
    inCalibrationMode = false;
    return 10.0;
  }
  
  float avgResistance = sum / validReadings;
  float calculatedRo = avgResistance / RO_CLEAN_AIR_FACTOR;
  
  // Validate Ro is in reasonable range - RELAXED RANGE
  if (calculatedRo < 0.5 || calculatedRo > 100.0) {
    handleError(ERROR_CALIBRATION_FAILED, "Invalid Ro");
    Serial.print("WARNING: Unusual Ro value: ");
    Serial.println(calculatedRo);
    inCalibrationMode = false;
    return 10.0;
  }
  
  lastCalibrationTime = millis();
  
  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║   CALIBRATION SUCCESSFUL! ✓       ║");
  Serial.println("╚════════════════════════════════════╝");
  Serial.print("Valid readings: ");
  Serial.print(validReadings);
  Serial.print("/");
  Serial.println(CALIBRATION_SAMPLE_TIMES);
  Serial.print("Final Ro value: ");
  Serial.print(calculatedRo, 3);
  Serial.println(" kΩ");
  
  inCalibrationMode = false;
  return calculatedRo;
}

/******************** Read Sensor with Validation ********************/
float MQRead(int mq_pin) {
  float sum = 0;
  int validReadings = 0;
  
  for (int i = 0; i < READ_SAMPLE_TIMES; i++) {
    int adc = readFilteredADC(mq_pin);
    if (adc < 0) continue;
    
    float resistance = MQResistanceCalculation(adc);
    if (resistance > 0) {
      sum += resistance;
      validReadings++;
    }
    delay(READ_SAMPLE_INTERVAL);
  }
  
  if (validReadings < READ_SAMPLE_TIMES * 0.6) {
    handleError(ERROR_INVALID_READING, "Unstable sensor");
    return -1;
  }
  
  return sum / validReadings;
}

/******************** Get Air Quality PPM - FIXED ********************/
float MQGetAirQuality(float rs_ro_ratio) {
  if (rs_ro_ratio <= 0) {
    Serial.print("DEBUG: Invalid ratio (<=0): ");
    Serial.println(rs_ro_ratio);
    return -1;
  }
  
  // CO2 approximation formula for MQ-135
  float ppm = 116.6020682 * pow(rs_ro_ratio, -2.769034857);
  
  // RELAXED sanity check - allow wider range
  if (ppm < 10 || ppm > 50000) {
    Serial.print("DEBUG: PPM out of range: ");
    Serial.print(ppm);
    Serial.print(" | Rs/Ro ratio: ");
    Serial.println(rs_ro_ratio);
    return -1; // Truly unrealistic value
  }
  
  // Additional debug info
  Serial.print("DEBUG: Calculated PPM: ");
  Serial.print(ppm, 1);
  Serial.print(" from Rs/Ro: ");
  Serial.println(rs_ro_ratio, 3);
  
  return ppm;
}

/******************** Get Quality Description ********************/
String getQualityDescription(float ppm) {
  if (ppm < EXCELLENT_THRESHOLD) return "Excellent";
  if (ppm < GOOD_THRESHOLD) return "Good";
  if (ppm < FAIR_THRESHOLD) return "Fair";
  if (ppm < POOR_THRESHOLD) return "Poor";
  return "Bad";
}

/******************** Print Help Menu ********************/
void printHelp() {
  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║       AVAILABLE COMMANDS          ║");
  Serial.println("╠════════════════════════════════════╣");
  Serial.println("║ CAL    - Start calibration        ║");
  Serial.println("║ INFO   - Show sensor information  ║");
  Serial.println("║ HELP   - Show this menu           ║");
  Serial.println("║ RESET  - Reset Ro to default     ║");
  Serial.println("║ DEBUG  - Toggle debug output      ║");
  Serial.println("╚════════════════════════════════════╝\n");
}

/******************** Handle Serial Commands ********************/
void handleSerialCommands() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toUpperCase();
    
    if (command == "CAL" || command == "CALIBRATE") {
      Serial.println("\n⚠️  CALIBRATION REQUESTED");
      Serial.println("═══════════════════════════════════");
      Serial.println("IMPORTANT:");
      Serial.println("1. Move sensor to CLEAN, OUTDOOR air");
      Serial.println("2. Wait 2-3 minutes for air to stabilize");
      Serial.println("3. Type 'START' to begin calibration");
      Serial.println("   or 'CANCEL' to abort");
      Serial.println("═══════════════════════════════════\n");
      
      // Wait for confirmation
      unsigned long startTime = millis();
      bool confirmed = false;
      
      while (millis() - startTime < 30000) {
        if (Serial.available() > 0) {
          String confirm = Serial.readStringUntil('\n');
          confirm.trim();
          confirm.toUpperCase();
          
          if (confirm == "START") {
            confirmed = true;
            break;
          } else if (confirm == "CANCEL") {
            Serial.println("Calibration cancelled.");
            return;
          }
        }
        delay(100);
      }
      
      if (!confirmed) {
        Serial.println("Calibration timeout - cancelled.");
        return;
      }
      
      // Start calibration
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Manual Calib.");
      lcd.setCursor(0, 1);
      lcd.print("Please wait...");
      
      Ro = MQCalibration(MQ_PIN);
      
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Recalibrated!");
      lcd.setCursor(0, 1);
      lcd.print("Ro=");
      lcd.print(Ro, 2);
      lcd.print(" kOhm");
      delay(3000);
      
      // FIX: Restore header after calibration
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Air Quality:");
      
    } else if (command == "INFO" || command == "STATUS") {
      Serial.println("\n╔════════════════════════════════════╗");
      Serial.println("║      SENSOR INFORMATION           ║");
      Serial.println("╚════════════════════════════════════╝");
      Serial.print("Current Ro: ");
      Serial.print(Ro, 3);
      Serial.println(" kΩ");
      Serial.print("Last calibration: ");
      Serial.print((millis() - lastCalibrationTime) / 1000);
      Serial.println(" seconds ago");
      
      // Current reading test
      Serial.println("\nCurrent sensor reading:");
      int adc = readFilteredADC(MQ_PIN);
      Serial.print("ADC value: ");
      Serial.println(adc);
      
      if (adc > 0) {
        float rs = MQResistanceCalculation(adc);
        Serial.print("Rs: ");
        Serial.print(rs, 2);
        Serial.println(" kΩ");
        
        float ratio = rs / Ro;
        Serial.print("Rs/Ro ratio: ");
        Serial.println(ratio, 3);
        
        float ppm = MQGetAirQuality(ratio);
        Serial.print("Calculated PPM: ");
        Serial.println(ppm, 0);
      }
      
      Serial.print("\nLast error code: ");
      Serial.println(lastError);
      Serial.print("ADC Pin: GPIO");
      Serial.println(MQ_PIN);
      Serial.println("════════════════════════════════════\n");
      
    } else if (command == "HELP" || command == "?") {
      printHelp();
      
    } else if (command == "RESET") {
      Serial.println("\n⚠️  Resetting Ro to default value (10.0)");
      Ro = 10.0;
      lastCalibrationTime = 0;
      Serial.println("✓ Reset complete. Recommend running calibration.\n");
      
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Ro Reset!");
      lcd.setCursor(0, 1);
      lcd.print("Recalibrate now");
      delay(3000);
      
      // FIX: Restore header after reset
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Air Quality:");
      
    } else if (command.length() > 0) {
      Serial.print("Unknown command: ");
      Serial.println(command);
      Serial.println("Type 'HELP' for available commands\n");
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  // Initialize LCD
  Wire.begin();
  lcd.init();
  lcd.backlight();
  
  lcd.setCursor(0, 0);
  lcd.print("MQ-135 System");
  lcd.setCursor(0, 1);
  lcd.print("Initializing...");
  delay(2000);
  
  Serial.println("\n╔════════════════════════════════════╗");
  Serial.println("║   MQ-135 Air Quality Monitor      ║");
  Serial.println("║   Version 2.3 (Fixed)             ║");
  Serial.println("╚════════════════════════════════════╝");
  Serial.println("\n⚠️  AUTO-CALIBRATION DISABLED");
  Serial.println("Using default Ro = 10.0 kΩ");
  Serial.println("Type 'CAL' to calibrate manually");
  Serial.println("Type 'HELP' for available commands\n");
  
  // FIX: Skip auto-calibration on startup
  // Set initial calibration time to prevent immediate reminder
  lastCalibrationTime = millis();
  
  Serial.print("System ready! Current Ro: ");
  Serial.print(Ro, 3);
  Serial.println(" kΩ\n");
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ready!");
  lcd.setCursor(0, 1);
  lcd.print("Ro=");
  lcd.print(Ro, 2);
  lcd.print(" kOhm");
  delay(3000);
  
  // FIX: Set proper header from the start
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Air Quality:");
  
  printHelp();
}

void loop() {
  // Handle serial commands
  handleSerialCommands();
  
  // Skip normal readings during calibration
  if (inCalibrationMode) {
    delay(100);
    return;
  }
  
  // Check if recalibration needed
  if (millis() - lastCalibrationTime > RECALIBRATION_INTERVAL) {
    Serial.println("\n⏰ REMINDER: 24 hours elapsed since last calibration");
    Serial.println("Type 'CAL' to recalibrate\n");
    lastCalibrationTime = millis() - (RECALIBRATION_INTERVAL - 3600000);
  }
  
  // Read sensor
  float rs = MQRead(MQ_PIN);
  
  if (rs < 0) {
    // FIX: Don't overwrite header when there's an error
    lcd.setCursor(0, 1);
    lcd.print("Sensor Error!   ");
    Serial.println("ERROR: Failed to read sensor");
    delay(2000);
    return;
  }
  
  float ratio = rs / Ro;
  
  // Debug output
  Serial.print("Rs: ");
  Serial.print(rs, 2);
  Serial.print(" kΩ | Ro: ");
  Serial.print(Ro, 2);
  Serial.print(" kΩ | Ratio: ");
  Serial.println(ratio, 3);
  
  float ppm = MQGetAirQuality(ratio);
  
  if (ppm < 0) {
    // FIX: Don't overwrite header when there's an invalid reading
    lcd.setCursor(0, 1);
    lcd.print("Invalid reading ");
    Serial.println("WARNING: Invalid PPM calculation");
    delay(2000);
    return;
  }
  
  String quality = getQualityDescription(ppm);
  
  // FIX: Clear only second line before updating
  lcd.setCursor(0, 1);
  lcd.print("                "); // Clear the line
  lcd.setCursor(0, 1);
  lcd.print(ppm, 0);
  lcd.print("ppm ");
  
  // Truncate quality text if needed
  String displayQuality = quality;
  if (displayQuality.length() > 5) {
    displayQuality = displayQuality.substring(0, 5);
  }
  lcd.print(displayQuality);
  
  // Detailed Serial output
  Serial.println("─────────────────────────");
  Serial.print("PPM: ");
  Serial.print(ppm, 0);
  Serial.print(" | Quality: ");
  Serial.println(quality);
  
  // Warning for poor air quality
  if (ppm > POOR_THRESHOLD) {
    Serial.println("⚠️  WARNING: Poor air quality detected!");
  }
  
  delay(2000);
}

// ## How to Use Serial Commands:

// ### 1. **Calibrate:**
// ```
// Type: CAL
// Then: START (to confirm) or CANCEL
// ```

// ### 2. **Get Info:**
// ```
// Type: INFO
// Shows: Ro, last calibration time, etc.
// ```

// ### 3. **Help Menu:**
// ```
// Type: HELP
// Shows: All available commands
// ```

// ### 4. **Reset Ro:**
// ```
// Type: RESET
// // Resets Ro to default 10.0