package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;



import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;


    @Configurable
    public class Flower {
        public static double FLOWER_DOWN_POSITION = 0.65;
        public static double FLOWER_UP_POSITION = 0.0;
        private Servo flowerServo;

        public Flower(HardwareMap hardwareMap) {
           flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        }
        public void down() {
            flowerServo.setPosition(FLOWER_DOWN_POSITION);
        }
        public void up() {
            flowerServo.setPosition(FLOWER_UP_POSITION);
        }
    }

