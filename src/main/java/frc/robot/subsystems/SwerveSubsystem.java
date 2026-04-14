// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.SwerveConstants;;

public class SwerveSubsystem extends SubsystemBase {
  /** Creates a new SwerveSubsystem. */
  private final SwerveModule leftFront;//左前方輪子
  private final SwerveModule leftBack;//左後方輪子
  private final SwerveModule rightFront;//右前方輪子
  private final SwerveModule rightBack;//右後方輪子

  private final Pigeon2 gyro;//陀螺儀
  private final Pigeon2Configuration gyroConfig;//陀螺儀設定

  private final SwerveDriveOdometry odometry;//利用陀螺儀角度與輪子行駛距離測算機器在場上的座標

  private final Field2d field;//顯示在Dashboard的虛擬圖像和路徑，用於觀看場上的位置與測算位置正不正確

  private double zSpeed;//旋轉速度
  
  /**
   * 
   */
  public SwerveSubsystem() {
    //左前輪的模組使用2顆馬達的ID及編碼器的ID和誤差值
    leftFront = new SwerveModule(
      SwerveConstants.leftFrontTurning_ID,
      SwerveConstants.leftFrontDrive_ID,
      SwerveConstants.leftFrontAbsolutedEncoder_ID,
      SwerveConstants.leftFrontOffset
            );
    //左後輪的模組使用2顆馬達的ID及編碼器的ID和誤差值
    rightFront = new SwerveModule(
      SwerveConstants.rightFrontTurning_ID,
      SwerveConstants.rightFrontDrive_ID,
      SwerveConstants.rightFrontAbsolutedEncoder_ID,
      SwerveConstants.rightFrontOffset);

    //右前輪的模組使用2顆馬達的ID及編碼器的ID和誤差值
    leftBack = new SwerveModule(
      SwerveConstants.leftBackTurning_ID,
      SwerveConstants.leftBackDrive_ID,
      SwerveConstants.leftBackAbsolutedEncoder_ID,
      SwerveConstants.leftBackOffset);

    //右後輪的模組使用2顆馬達的ID及編碼器的ID和誤差值
    rightBack = new SwerveModule(
      SwerveConstants.rightBackTurning_ID,
      SwerveConstants.rightBackDrive_ID,
      SwerveConstants.rightBackAbsolutedEncoder_ID,
      SwerveConstants.rightBackOffset);
    //初始化陀螺儀及設定
     gyro = new Pigeon2(SwerveConstants.gyro_ID);
     gyroConfig = new Pigeon2Configuration();
    //校正陀螺儀的偏差值
     gyroConfig.MountPose.MountPoseYaw = 0;//水平旋轉的
     gyroConfig.MountPose.MountPosePitch = 0;//前後翹起的
     gyroConfig.MountPose.MountPoseRoll = 0;//左右(比如安裝在柱子上之類的)
    //導入設定
     gyro.getConfigurator().apply(gyroConfig);
    //初始化虛擬路徑
     field = new Field2d();
    //利用swerveKinematics，陀螺儀角度，輪子行駛的距離，和機器的位置計算座標
     odometry = new SwerveDriveOdometry(ModuleConstants.swerveKinematics, getRotation(), getModulesPosition(), getRobotPose());
    //呼叫下方void重置陀螺儀
     resetGyro();
  }

  public ChassisSpeeds getChassisSpeed() {
    return ModuleConstants.swerveKinematics.toChassisSpeeds(getModuleStates());
  }//回傳計算的目標速度

  public Pose2d getRobotPose() {
    return field.getRobotPose();
  }//回傳機器的位置

  public Rotation2d getRotation() {
    return gyro.getRotation2d();
  }//回傳陀螺儀的角度

  public SwerveModulePosition[] getModulesPosition() {
    return new SwerveModulePosition[]{
      leftFront.getPosition(),
      rightFront.getPosition(),
      leftBack.getPosition(),
      rightBack.getPosition()
    };
  }//回傳輪子行駛的距離及角度

  public SwerveModuleState[] getModuleStates() {
    return new SwerveModuleState[]{
      leftFront.getState(),
      rightFront.getState(),
      leftBack.getState(),
      rightBack.getState()
    };
  }//回傳輪子的現狀態(速度)

  //限制四顆輪子的最大速度(手動)
  //如果有一個輪子超過就會把四顆輪子一起調低成一定的比例
  public void setModouleStates(SwerveModuleState[] desiredStates) {
      SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, SwerveConstants.maxDriveSpeed_MeterPerSecond);
      leftFront.setState(desiredStates[0]);//接收指令的順序
      rightFront.setState(desiredStates[1]);
      leftBack.setState(desiredStates[2]);
      rightBack.setState(desiredStates[3]);
  }
  //自動模式功能同上
  public void setModouleStates_Auto(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, SwerveConstants.maxDriveSpeed_MeterPerSecond);
    leftFront.setState(desiredStates[0]);
    rightFront.setState(desiredStates[1]);
    leftBack.setState(desiredStates[2]);
    rightBack.setState(desiredStates[3]);
}

  public void resetGyro() {
    gyro.reset();//重置陀螺儀
  }

  public void drive(double xSpeed, double ySpeed, double zSpeed, boolean fieldOrient) {
    SwerveModuleState[] state;
    //將搖桿值換成實際速度
    xSpeed = xSpeed * SwerveConstants.maxDriveSpeed_MeterPerSecond;
    ySpeed = ySpeed * SwerveConstants.maxDriveSpeed_MeterPerSecond;
    zSpeed = zSpeed * Math.toRadians(SwerveConstants.maxAngularVelocity_Angle);//將角度轉成度數(0-360)
    this.zSpeed = zSpeed;//儲存旋轉的速度
    if(fieldOrient) {//場地導向以場地為前方開車
      state = ModuleConstants.swerveKinematics.toSwerveModuleStates(ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, zSpeed, getRotation()));
    }else{//車頭導向以車頭為前方開車
      state = ModuleConstants.swerveKinematics.toSwerveModuleStates(new ChassisSpeeds(xSpeed, ySpeed, zSpeed));
    }
    setModouleStates(state);//將設定寫入
  } 

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    odometry.update(getRotation(), getModulesPosition());//更新機器在場上的座標
    field.setRobotPose(odometry.getPoseMeters());//利用座標重新計算為置
    //顯示編碼器角度
    SmartDashboard.putNumber("Swerve/leftFrontAbsolutePosion", leftFront.getTurningPosition());
    SmartDashboard.putNumber("Swerve/leftBackAbsolutePosion", leftBack.getTurningPosition());
    SmartDashboard.putNumber("Swerve/rightFrontAbsolutePosion", rightFront.getTurningPosition());
    SmartDashboard.putNumber("Swerve/rightBackAbsolutePosion", rightBack.getTurningPosition());
    //顯示轉向馬達位置
    SmartDashboard.putNumber("Swerve/leftFrontTurningMotorPosition", leftFront.getTurningMotorPosition());
    SmartDashboard.putNumber("Swerve/leftBackTurningMotorPosition", leftBack.getTurningMotorPosition());
    SmartDashboard.putNumber("Swerve/rightFrontTurningMotorPosition", rightFront.getTurningMotorPosition());
    SmartDashboard.putNumber("Swerve/rightBackTurningMotorPosition", rightBack.getTurningMotorPosition());
    //顯示驅動馬達位置
    SmartDashboard.putNumber("Swerve/leftFrontDrivingMotorPosition", leftFront.getDrivePosition());
    SmartDashboard.putNumber("Swerve/leftBackDrivingMotorPosition", leftBack.getDrivePosition());
    SmartDashboard.putNumber("Swerve/rightFrontDrivingMotorPosition", rightFront.getDrivePosition());
    SmartDashboard.putNumber("Swerve/rightBackDrivingMotorPosition", rightBack.getDrivePosition());
    SmartDashboard.putNumber("Swerve/zSpeed", zSpeed);
  }
}
