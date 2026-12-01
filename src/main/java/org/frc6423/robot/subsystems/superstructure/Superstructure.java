//I am confused because all the things you said to add to superstructure is already here




package org.frc6423.robot.subsystems.superstructure;

import org.frc6423.robot.subsystems.superstructure.arm.ArmIO;
import org.frc6423.robot.subsystems.superstructure.arm.ArmIOSim;

import org.frc6423.robot.subsystems.superstructure.intake.IntakeIO;
import org.frc6423.robot.subsystems.superstructure.intake.IntakeIOSim;

import org.frc6423.robot.subsystems.superstructure.elevator.ElevatorIO;
import org.frc6423.robot.subsystems.superstructure.elevator.ElevatorIOSim;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

import org.wpilib.command3.StateMachine;

public class Superstructure implements Mechanism {
    
    @Logged(name = "Arm")
    private final ArmIO mArm;

    @Logged(name = "Intake")
    private final IntakeIO mIntake;

    @Logged(name = "Elevator")
    private final ElevatorIO mElevator;

     

    private Superstructure(ArmIO mArm, IntakeIO intake, ElevatorIO elevator) {
        this.mArm = mArm;
        this.mIntake = intake;
        this.mElevator = elevator;

        StateMachine sm = new StateMachine("States");

        //I am confused about what to put in the addStates for statemachines
        //so gonna ask at next meeting
        var stowState = sm.addState(mArm.zero(),mIntake.zero(),mElevator.zero());
        var intakeState = sm.addState(mArm.zero(),mIntake.zero(),mElevator.zero());
        var scoringState = sm.addState(mArm.zero(),mIntake.zero(),mElevator.zero());

        stowState.switchTo(intakeState).when(mDriverController.L3());
        stowState.switchTo(scoringState).when(mDriverController.L4());

        intakeState.switchTo(stowState).whenComplete();
        scoringState.switchTo(stowState).whenComplete();
        
        sm.setInitialState(stowState);
    }

    public static Superstructure create() {
        ArmIO arm = new ArmIOSim();
        IntakeIO intake = new IntakeIOSim();
        ElevatorIO elevator = new ElevatorIOSim();

        return new Superstructure(arm, intake, elevator);
    }

    public void periodic() {
        mArm.periodic();
        mIntake.periodic();
        mElevator.periodic();
    }

    public Command setPoseReady() {
        return run(coroutine -> {
            mArm.setAngleSetpoint(ArmIO.POSE_READY);
        }).named("Set Superstructure to Ready Pose");
    }

    public Command setIntakePosition(double angleDegrees) {
        return run(coroutine -> {
            mIntake.setAngleSetpoint(angleDegrees);
        }).named("Set Intake Position");
    }

    public Command intake() {
        return setIntakePosition(IntakeIO.POSE_INTAKE);
    }

    public Command stowIntake() {
        return setIntakePosition(IntakeIO.POSE_STOW);
    }

    public Command handoffIntake() {
        return setIntakePosition(IntakeIO.POSE_HANDOFF);
    }

    public Command setElevatorPosition(double heightMeters) {
        return run(coroutine -> {
            mElevator.setHeightSetpoint(heightMeters);
        }).named("Set Elevator Position");
    }

    public Command elevatorReady() {
        return setElevatorPosition(ElevatorIO.POSE_READY);
    }

    public Command elevatorHandoff() {
        return setElevatorPosition(ElevatorIO.POSE_HANDOFF);
    }

    public Command elevatorScoreL2() {
        return setElevatorPosition(ElevatorIO.POSE_SCORE_L2);
    }

    public Command elevatorScoreL3() {
        return setElevatorPosition(ElevatorIO.POSE_SCORE_L3);
    }

    public Command elevatorScoreL4() {
        return setElevatorPosition(ElevatorIO.POSE_SCORE_L4);
    }
}
