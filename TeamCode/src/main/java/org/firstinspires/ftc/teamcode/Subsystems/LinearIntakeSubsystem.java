package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Libraries.CuttlefishFTCBridge.src.devices.CuttleDigital;
import org.firstinspires.ftc.teamcode.Libraries.CuttlefishFTCBridge.src.utils.Direction;
import org.firstinspires.ftc.teamcode.Libraries.MMLib.Subsystems.Motor.Position.PositionPidSubsystem;
import org.firstinspires.ftc.teamcode.MMRobot;

import Ori.Coval.Logging.AutoLog;

@Config
@AutoLog

public class LinearIntakeSubsystem extends PositionPidSubsystem {

    //TODO: generic values

    public static double KP = 0.09;
    public static double KI = 0.001;
    public static double KD = 0.002;

    public static double POSITION_TOLERANCE = 1;

    public static LinearIntakeSubsystemAutoLogged instance;

    public static synchronized LinearIntakeSubsystemAutoLogged getInstance() {
        if (instance == null) {
            instance = new LinearIntakeSubsystemAutoLogged("LinearIntakeSubsystem");
        }
        return instance;
    }
    public LinearIntakeSubsystem(String subsystemName) {
        super(subsystemName);

        MMRobot mmRobot = MMRobot.getInstance();


        withEncoder(mmRobot.controlHub,1,27.46, Direction.REVERSE);

        withMotor(mmRobot.controlHub, 4, Direction.REVERSE);

        withZeroSwitch(new CuttleDigital(mmRobot.expansionHub,1));

        withZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        withPid(KP, KI, KD);

        withPositionTolerance(POSITION_TOLERANCE);

        withZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        withSetDefaultCommand(holdCurrentSetPointCommand());

        withDebugPidSuppliers(
                ()-> KP,
                ()->KI,
                ()->KD,
                null,
                ()->POSITION_TOLERANCE,
                null,
                null,
                null
        );
    }
}
