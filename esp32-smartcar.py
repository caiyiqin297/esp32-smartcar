from machine import Pin, PWM, ADC
import time

# ==================== 截图要求全局常量 ====================
LOOP_DELAY_MS = 10          # 主循环10ms延时
DEBUG_INTERVAL_MS = 500     # 串口打印间隔由100改为500

class SmartCar:
    def __init__(self):
        # --- 1. 硬件/频率配置 ---
        self.PWM_FREQ = 2000
        
        # --- 2. 状态机与多套 PD 参数配置 ---
        self.SPEED_REF = 60.0 
        self.TURN_THRESHOLD = 0.8     # 偏差阈值
        
        # 直线参数
        self.STRAIGHT_BASE_SPEED = 85
        self.STRAIGHT_KP = 6.0
        self.STRAIGHT_KD = 8.0
        
        # 转弯参数
        self.TURN_BASE_SPEED = 55
        self.TURN_KP = 15.0
        self.TURN_KD = 21.0
        
        self.state = "STRAIGHT"
        
        # --- 3. 记忆变量 ---
        self.last_error = 0        
        self.last_line_position = 0 

        # --- 4. 电机引脚（完全保留你修改后的引脚不改动）---
        self.pwm_m1_in1 = PWM(Pin(25, Pin.OUT), freq=self.PWM_FREQ, duty=0)
        self.pwm_m1_in2 = PWM(Pin(14, Pin.OUT), freq=self.PWM_FREQ, duty=0)
        self.pwm_m2_in1 = PWM(Pin(13, Pin.OUT), freq=self.PWM_FREQ, duty=0)
        self.pwm_m2_in2 = PWM(Pin(15, Pin.OUT), freq=self.PWM_FREQ, duty=0)

        # --- 5. 5路灰度ADC ---
        self.adc_pins = {'adc1': 27, 'adc2': 33, 'adc3': 32, 'adc4': 35, 'adc5': 34}
        self.adc_objects = {}
        for name, pin_num in self.adc_pins.items():
            adc = ADC(Pin(pin_num))
            adc.atten(ADC.ATTN_11DB)
            adc.width(ADC.WIDTH_12BIT)
            self.adc_objects[name] = adc
            
        # 灰度阈值
        self.threshold = {
            'adc1': 650,
            'adc2': 450,
            'adc3': 1100,
            'adc4': 400,
            'adc5': 550,
        }
        print("🚗 动态PD巡线小车初始化完成！")

    def set_motor_left(self, speed):
        """左电机M1控制"""
        speed = max(min(speed, 100), -100)
        if speed > 0:
            self.pwm_m1_in1.duty(int(speed * 1023 / 100))
            self.pwm_m1_in2.duty(0)
        elif speed < 0:
            self.pwm_m1_in1.duty(0)
            self.pwm_m1_in2.duty(int(abs(speed) * 1023 / 100))
        else:
            self.pwm_m1_in1.duty(0)
            self.pwm_m1_in2.duty(0)

    def set_motor_right(self, speed):
        """右电机M2控制"""
        speed = max(min(speed, 100), -100)
        if speed > 0:
            self.pwm_m2_in1.duty(int(speed * 1023 / 100))
            self.pwm_m2_in2.duty(0)
        elif speed < 0:
            self.pwm_m2_in1.duty(0)
            self.pwm_m2_in2.duty(int(abs(speed) * 1023 / 100))
        else:
            self.pwm_m2_in1.duty(0)
            self.pwm_m2_in2.duty(0)

    def move(self, left_speed, right_speed):
        self.set_motor_left(left_speed)
        self.set_motor_right(right_speed)

    def get_binary_sensors(self):
        """读取灰度二值化"""
        states = []
        for name in ['adc1', 'adc2', 'adc3', 'adc4', 'adc5']:
            raw_val = self.adc_objects[name].read()
            states.append(1 if raw_val > self.threshold[name] else 0)
        return states

    def get_position_error(self, s):
        """计算线路偏差"""
        weights = [-2.2, -1, 0, 1, 2.2]
        sum_weight = 0
        active_sensors = 0
        for i in range(5):
            if s[i] == 1:
                sum_weight += weights[i]
                active_sensors += 1
        if active_sensors == 0:
            return None
        return sum_weight / active_sensors

    def auto_drive(self):
        s = self.get_binary_sensors()
        error = self.get_position_error(s)
        
        # 冲出赛道丢线，反转原地转向逻辑（修复转圈）
        if error is None:
            if self.last_line_position < 0:
                self.move(80, -35)  # 原左转改为右转
            elif self.last_line_position > 0:
                self.move(-35, 80)  # 原右转改为左转
            else:
                self.move(50, 50)
            return

        if error != 0:
            self.last_line_position = error
            
        # 十字路口直走
        if sum(s) >= 4:
            self.move(self.STRAIGHT_BASE_SPEED, self.STRAIGHT_BASE_SPEED)
            return

        # 状态切换
        if abs(error) > self.TURN_THRESHOLD:
            self.state = "TURN"
            base_kp = self.TURN_KP
            base_kd = self.TURN_KD
            current_base_speed = self.TURN_BASE_SPEED
        else:
            self.state = "STRAIGHT"
            base_kp = self.STRAIGHT_KP
            base_kd = self.STRAIGHT_KD
            current_base_speed = self.STRAIGHT_BASE_SPEED - (abs(error) * 25)
            current_base_speed = max(current_base_speed, 45)

        # PD缩放计算
        ratio = current_base_speed / self.SPEED_REF
        kp_eff = base_kp * ratio
        kd_eff = base_kd * ratio
        
        derivative = error - self.last_error
        output = (kp_eff * error) + (kd_eff * derivative)
        self.last_error = error
        
        # ==========核心修复：左右轮速度互换，修正电机反向导致转圈==========
        right_speed = current_base_speed + output
        left_speed = current_base_speed - output
        
        # 速度限幅
        left_speed = max(-100, min(100, left_speed))
        right_speed = max(-100, min(100, right_speed))
        
        self.move(left_speed, right_speed)

    def stop(self):
        self.move(0, 0)
        self.pwm_m1_in1.deinit()
        self.pwm_m1_in2.deinit()
        self.pwm_m2_in1.deinit()
        self.pwm_m2_in2.deinit()
        print("🚨 停车，PWM释放完成")

def main():
    car = SmartCar()
    print("1秒后启动巡线...")
    time.sleep(1)
    
    last_print_ms = time.ticks_ms()
    try:
        while True:
            car.auto_drive()
            
            # 500ms串口打印调试信息
            now_ms = time.ticks_ms()
            if time.ticks_diff(now_ms, last_print_ms) >= DEBUG_INTERVAL_MS:
                print(f"状态:{car.state}, 偏差:{car.last_error:.2f}")
                last_print_ms = now_ms

            # 使用常量统一延时
            time.sleep_ms(LOOP_DELAY_MS)
    except KeyboardInterrupt:
        car.stop()

if __name__ == "__main__":
    main()