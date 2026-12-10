const int potentiometer = A0;
const int feedbackPin = A1;
const int PWM = 3;


// Converter parameters
float Vin = 4.5;


// Feedback divider
float Rtop = 100000.0;
float Rbottom = 10000.0;


// PWM limits
const int PWM_MAX = 230;
const int PWM_MIN = 0;


// PID gains
float Kp = 0.1;
float Ki = 0.001;
float Kd = 0.02;


// PID variables
float integral = 0;
float previous_error = 0;
float previous_measurement = 0;

float pwm = 0;


// Sampling time
const float Ts = 0.005;   // 5ms = 200Hz

unsigned long previous_time = 0;


// Integral limits
const float INTEGRAL_LIMIT = 30;



void setup()
{
    Serial.begin(9600);

    pinMode(PWM, OUTPUT);


    // Increase PWM frequency
    TCCR2B = (TCCR2B & 0b11111000) | 0b00000001;


    previous_time = millis();
}



float readFiltered(int pin)
{
    long sum = 0;

    for(int i=0;i<8;i++)
    {
        sum += analogRead(pin);
        delayMicroseconds(100);
    }

    return sum / 8.0;
}




void loop()
{

    // Run controller every Ts seconds
    unsigned long current_time = millis();

    if((current_time - previous_time) < Ts*1000)
        return;


    previous_time = current_time;



    // -------------------------
    // Read sensors
    // -------------------------

    float pot = readFiltered(potentiometer);
    float adc = readFiltered(feedbackPin);



    // Convert ADC to voltage
    float Vsense = adc * (5.0 / 1023.0);

    float Vmeasured =
        Vsense * (Rtop + Rbottom) / Rbottom;



    // -------------------------
    // Potentiometer voltage setpoint
    // -------------------------

    // 5V minimum -> 25V maximum
    float Vtarget = map(pot,0,1023,500,2500)/100.0;



    // Error
    float error = Vtarget - Vmeasured;



    // -------------------------
    // PID
    // -------------------------


    // Integral term
    integral += error * Ts;

    integral = constrain(
        integral,
        -INTEGRAL_LIMIT,
        INTEGRAL_LIMIT
    );



    // Derivative on measurement
    float derivative =
        -(Vmeasured - previous_measurement)/Ts;



    float output =
        Kp*error +
        Ki*integral +
        Kd*derivative;



    // Increment PWM
    pwm += output;



    // Limit PWM
    pwm = constrain(
        pwm,
        PWM_MIN,
        PWM_MAX
    );



    // Anti windup
    if(pwm >= PWM_MAX || pwm <= PWM_MIN)
    {
        integral -= error*Ts;
    }



    previous_error = error;
    previous_measurement = Vmeasured;



    analogWrite(PWM,(int)pwm);



    // Debug
    //Serial.print("Target: ");
    //Serial.print(Vtarget);

    //Serial.print("V  Output: ");
    Serial.println(Vmeasured);

    //Serial.print("V  PWM: ");
    //Serial.println(pwm);

}