// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public final class Constants {
  
  public static class OperatorConstants {
    public static final double kJoystickDeadBand = 0.1;      // 搖桿死區（忽略小晃動）
    public static final int kDriverControllerPort = 0;       // 駕駛手把的 USB 
    public static final int kOperatorControllerPort = 1;     // 操作員手把的 USB 連接埠
  }

  // 限制輸出值不超過最大值
  public static double setMaxOutput(double output, double maxOutput){
    return Math.min(maxOutput, Math.max(-maxOutput, output));
  }

  public static class ModuleConstants {
    
    public static final double pidRangeMin = -180;   // PID 控制的最小角度
    public static final double pidRangeMax = 180;    // PID 控制的最大角度

    public static final double wheelDiameterMeters = Units.inchesToMeters(4);  // 輪子直徑

    public static final double driveGearRatio = 1/5.36;      // 驅動馬達齒輪比
    public static final double turningGearRatio = 1.0/(150/7); // 轉向馬達齒輪比

    public static final double driveVelocityConversionFactor =  (1/driveGearRatio)*wheelDiameterMeters*Math.PI;  // 速度轉換

    public static final double drivePositionConversionFactor = (1/driveGearRatio)*wheelDiameterMeters*Math.PI;  // 位置轉換

    public static final double driveEncoderRot2MeterPerSec = driveGearRatio*Math.PI*wheelDiameterMeters;  // 編碼器轉速 
    public static final double driveEncoderRot2Meter = driveGearRatio*Math.PI*wheelDiameterMeters;       // 編碼器圈數
    public static final double turningEncoderRot2RadPerSec = turningGearRatio*2*Math.PI;                 // 轉向編碼器轉速 
    public static final double driveEncoderRot2MeterPerMin = driveEncoderRot2MeterPerSec*60;             // 公尺/秒
    public static final double driveEncoderRot2RadPerMin = turningEncoderRot2RadPerSec*60;               // 弧度/秒 
    public static final double kModuleDistance = Units.inchesToMeters(22.24);  // 模組到車中心的距離

    // 定義四個輪子的位置
    public static SwerveDriveKinematics swerveKinematics = new SwerveDriveKinematics(
      new Translation2d(kModuleDistance/2,  kModuleDistance/2),  // 左前輪（+X, +Y）
      new Translation2d(kModuleDistance/2, -kModuleDistance/2),  // 右前輪（+X, -Y）
      new Translation2d(-kModuleDistance/2,  kModuleDistance/2), // 左後輪（-X, +Y）
      new Translation2d(-kModuleDistance/2, -kModuleDistance/2)  // 右後輪（-X, -Y）
    );
    
    public static final double turningPidController_Kp = 0.013;   // 比例增益
    public static final double turningPidController_Ki = 0;       // 積分增益
    public static final double turningPidController_Kd = 0.0001;  // 微分增益

    public static final double driveFeedforward_Ks = 0.13;  // 靜摩擦力補償
    public static final double driveFeedforward_Kv = 2;     // 速度補償

  }

  public class SwerveConstants {
    
    public static final int leftFrontDrive_ID = 2;   // 左前驅動馬達
    public static final int leftBackDrive_ID = 1;    // 左後驅動馬達
    public static final int rightFrontDrive_ID = 3;  // 右前驅動馬達
    public static final int rightBackDrive_ID = 4;   // 右後驅動馬達

    public static final int leftFrontTurning_ID = 15;   // 左前轉向馬達
    public static final int leftBackTurning_ID = 5;     // 左後轉向馬達
    public static final int rightFrontTurning_ID = 16;  // 右前轉向馬達
    public static final int rightBackTurning_ID = 17;   // 右後轉向馬達

    public static final int leftFrontAbsolutedEncoder_ID = 42;  // 左前編碼器
    public static final int leftBackAbsolutedEncoder_ID = 41;   // 左後編碼器
    public static final int rightFrontAbsolutedEncoder_ID = 43; // 右前編碼器
    public static final int rightBackAbsolutedEncoder_ID = 44;  // 右後編碼器

    public static final double leftFrontOffset = -0.342285;   // 左前輪偏移
    public static final double leftBackOffset = 0.144287;     // 左後輪偏移
    public static final double rightFrontOffset = -0.27856;   // 右前輪偏移
    public static final double rightBackOffset = 0.155029;    // 右後輪偏移

    public static final int gyro_ID = 56;  // Pigeon2 陀螺儀的 CAN ID

    public static final double wheelDiameterMeters = Units.inchesToMeters(4);  // 輪子直徑（4英寸）

    public static final double pathingMoving_Kp = 0;  // 移動比例增益
    public static final double pathingMoving_Ki = 0;  // 移動積分增益
    public static final double pathingMoving_Kd = 0;  // 移動微分增益

    public static final double pathingtheta_Kp = 0;   // 角度比例增益
    public static final double pathingtheta_Ki = 0;   // 角度積分增益
    public static final double pathingtheta_Kd = 0;   // 角度微分增益

    public static final double maxOutput = 0;  // 最大輸出

    public static final double maxDriveSpeed_MeterPerSecond = 5.94;  // 最大移動速度
    public static final double kDriveBaseRadius = 15.73 * 0.0254;    // 底盤半徑
    public static final double maxAngularVelocity_Angle = 850;       // 最大旋轉速度
  
  }
}