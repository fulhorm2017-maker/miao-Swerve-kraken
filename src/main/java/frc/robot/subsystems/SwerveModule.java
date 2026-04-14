// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ModuleConstants;;

public class SwerveModule extends SubsystemBase {
  /** Creates a new SwerveModule. */
  private final TalonFX turningMotor;//轉向馬達
  private final TalonFX driveMotor;//前進的驅動馬達
  //轉向及驅動馬達的設定
  private final TalonFXConfiguration turningConfig;
  private final TalonFXConfiguration driveConfig;

  private final CANcoder absolutedEncoder;//絕對編碼器讀取角度
  private final CANcoderConfiguration cancoderConfig;//編碼器的設定

  private final PIDController turningPidController;//PID控制器用來達到目標角度
  private final SimpleMotorFeedforward driveFeedForward;//利用需要的電壓達到目標速度

  public SwerveModule(int turningMotor_ID, int driveMotor_ID, int absolutedEncoder_ID, double offset) {
    //初始化馬達及相應的ID
    turningMotor = new TalonFX(turningMotor_ID);
    driveMotor = new TalonFX(driveMotor_ID);
    //初始化馬達設定
    turningConfig = new TalonFXConfiguration();
    driveConfig = new TalonFXConfiguration();
    //初始化絕對編碼器即設定
    absolutedEncoder = new CANcoder(absolutedEncoder_ID);
    cancoderConfig = new CANcoderConfiguration();
    //初始化PID控制器及相應的常數Kp/ki/kd
    turningPidController = new PIDController(ModuleConstants.turningPidController_Kp, ModuleConstants.turningPidController_Ki, ModuleConstants.turningPidController_Kd);
    //設定角度為一個循環可以從360-0度沒有邊界達到最短路徑
    turningPidController.enableContinuousInput(ModuleConstants.pidRangeMin, ModuleConstants.pidRangeMax);
    //初始化前饋及使用常數ks/kv
    driveFeedForward = new SimpleMotorFeedforward(ModuleConstants.driveFeedforward_Ks, ModuleConstants.driveFeedforward_Kv);
    //設定轉向馬達以順時針為正轉
    turningConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    //設定驅動馬達以逆時針為正轉
    driveConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    //設定CANcoder角度以逆時針開始計算
    cancoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    // cancoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = AbsoluteSensorDiscontinuityPoint.Unsigned_0To1;
    cancoderConfig.MagnetSensor.MagnetOffset = offset;//校正CANcoder與輪子安裝時的偏差值
    //將設定導入硬體
    turningMotor.getConfigurator().apply(turningConfig);
    driveMotor.getConfigurator().apply(driveConfig);
    absolutedEncoder.getConfigurator().apply(cancoderConfig);

    //設定馬達模式為煞車
    turningMotor.setNeutralMode(NeutralModeValue.Brake);
    driveMotor.setNeutralMode(NeutralModeValue.Brake);

    resetEncoder();//運行下方void中的方法重置編碼器
  }

  public void resetEncoder() {
    driveMotor.setPosition(0);//驅動馬達的編碼器歸0
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(getDriveVelocity(), Rotation2d.fromDegrees(getTurningAngle()));
  }//回傳機器的狀態(速度與角度)

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getDrivePosition(), Rotation2d.fromDegrees(getTurningAngle()));
  }//回傳機器的位置

  public double getDriveVelocity() {
    return driveMotor.getVelocity().getValueAsDouble()*ModuleConstants.driveEncoderRot2Meter;
  }//將馬達的旋轉速度轉換成角度

  public double getDrivePosition() {
    return driveMotor.getPosition().getValueAsDouble();//*ModuleConstants.driveEncoderRot2Meter
  }//回傳驅動馬達的位置

  public double getTurningPosition() {
    return absolutedEncoder.getAbsolutePosition().getValueAsDouble();
  }//回傳CANcoder的角度

  public double getTurningMotorPosition(){
    return turningMotor.getPosition().getValueAsDouble();
  }//回傳馬達的位置

  public double getTurningAngle() {
    return absolutedEncoder.getAbsolutePosition().getValueAsDouble()*360;
  }//回傳CANcoder的角度*360度轉換單位

  public void stopMotor() {
    driveMotor.set(0);
    turningMotor.set(0);
  }//停止馬達

  public void setState(SwerveModuleState state) {
    // Turn Motor
    state.optimize(getState().angle);
    double turningMotorOutput = turningPidController.calculate(getState().angle.getDegrees(), state.angle.getDegrees());//目標速度
    turningMotor.set(turningMotorOutput);//執行指令
    // Drive motor
    double driveMotorOutput = driveFeedForward.calculate(state.speedMetersPerSecond)/12;//計算多少電壓達比例
    driveMotor.set(driveMotorOutput);//執行指令
  }



  @Override
  public void periodic() {
  }
}
