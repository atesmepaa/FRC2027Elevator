package frc.robot.Subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class ElevatorSubsystem extends SubsystemBase{
    private final SparkMax masterNeo = new SparkMax(9,MotorType.kBrushless);
    private final SparkMax slaveNeo = new SparkMax(31, MotorType.kBrushless);

    private final double elevatorBottom = 5;
    private final double elevatorMid = 85;
    private final double elevatorTop = 170;

    private final SparkClosedLoopController neoPID;
    private final SparkMaxConfig neoConfig;

    private final double GEAR_RATIO = 6;

    public ElevatorSubsystem() {
        neoPID = masterNeo.getClosedLoopController();
        neoConfig = new SparkMaxConfig();

        SparkMaxConfig slaveConfig = new SparkMaxConfig();
        slaveConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(60);
        slaveConfig.follow(9);

        neoConfig.closedLoop
            .p(0.014, ClosedLoopSlot.kSlot0)
            .i(0, ClosedLoopSlot.kSlot0)
            .d(0.0056, ClosedLoopSlot.kSlot0)
            .outputRange(-1,1, ClosedLoopSlot.kSlot0)

            .p(0.014, ClosedLoopSlot.kSlot1)
            .i(0, ClosedLoopSlot.kSlot1)
            .d(0.0056, ClosedLoopSlot.kSlot1)
            .outputRange(-0.3,0.3, ClosedLoopSlot.kSlot1);

          //.p(0.014, ClosedLoopSlot.kSlot2)
          //.i(0, ClosedLoopSlot.kSlot2)
          //.d(0.0056, ClosedLoopSlot.kSlot2)
          //.outputRange(-0.5, 0.5, ClosedLoopSlot.kSlot2);

        neoConfig.closedLoop.feedForward.kG(0.48, ClosedLoopSlot.kSlot0);
        neoConfig.closedLoop.feedForward.kG(0.48, ClosedLoopSlot.kSlot1);
      //neoConfig.closedLoop.feedForward.kG(0.48, ClosedLoopSlot.kSlot2);

      //neoConfig.closedLoop.maxMotion
        //     .cruiseVelocity(3000, ClosedLoopSlot.kSlot2)   // motor RPM x 6
        //     .maxAcceleration(6000, ClosedLoopSlot.kSlot2)
        //     .allowedProfileError(5, ClosedLoopSlot.kSlot2);

        neoConfig.inverted(true);
        neoConfig.idleMode(IdleMode.kBrake);
        neoConfig.smartCurrentLimit(60);
        neoConfig.encoder.positionConversionFactor(GEAR_RATIO).velocityConversionFactor(GEAR_RATIO);
        
        masterNeo.configure(
            neoConfig,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters
        );

        slaveNeo.configure(
            slaveConfig, 
            ResetMode.kResetSafeParameters, 
            PersistMode.kPersistParameters
        );
    }


    public void goToTop() {
        neoPID.setSetpoint(elevatorTop, ControlType.kPosition, ClosedLoopSlot.kSlot0);
    }
    public void goToMid() {
        neoPID.setSetpoint(elevatorMid, ControlType.kPosition, ClosedLoopSlot.kSlot0);
    }
    public void goToBottom() {
        neoPID.setSetpoint(elevatorBottom, ControlType.kPosition, ClosedLoopSlot.kSlot1);
    }
    public Command resetPositionTo(double position) {
    return runOnce(() -> {
        masterNeo.stopMotor();
        masterNeo.getEncoder().setPosition(position);
    }).ignoringDisable(true);
    }
}
