package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.util.WPIUtilJNI;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.AutoConstants.DrivePIDController;
import frc.robot.Constants.AutoConstants.RotationPIDController;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.DriveConstants.MotorConstants;
import frc.robot.Constants.DriveConstants.SwerveModuleConstants;
import frc.robot.simulationSystems.SwerveGyroSimulation;
import frc.utils.SwerveUtils;
import edu.wpi.first.wpilibj.DriverStation;

import java.lang.ModuleLayer.Controller;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import edu.wpi.first.math.VecBuilder;

import org.photonvision.EstimatedRobotPose;

// import frc.utils.ExtraFunctions; // Hata vermemesi için kapattık
// import frc.robot.subsystems.PhotonCameraSystem; // Hata vermemesi için kapattık

public class DriveSubsystem extends SubsystemBase implements AutoCloseable {
  private final AHRS navX = new AHRS(NavXComType.kMXP_SPI);
  private final Field2d field = new Field2d();

  private final LocalizationSubsystem localizationSubsystem = new LocalizationSubsystem();

  private Rotation2d fieldOrientationRotateBy = new Rotation2d();
  private boolean forceRobotOriented = false;

  private final MAXSwerveModule frontLeft =
      new MAXSwerveModule(
          MotorConstants.kFrontLeftDrivingCanID,
          MotorConstants.kFrontLeftTurningCanID,
          SwerveModuleConstants.kFrontLeftChassisAngularOffset,
          false);

  private final MAXSwerveModule frontRight =
      new MAXSwerveModule(
          MotorConstants.kFrontRightDrivingCanID,
          MotorConstants.kFrontRightTurningCanID,
          SwerveModuleConstants.kFrontRightChassisAngularOffset,
          true);

  private final MAXSwerveModule rearLeft =
      new MAXSwerveModule(
          MotorConstants.kRearLeftDrivingCanID,
          MotorConstants.kRearLeftTurningCanID,
          SwerveModuleConstants.kBackLeftChassisAngularOffset,
          false);

  private final MAXSwerveModule rearRight =
      new MAXSwerveModule(
          MotorConstants.kRearRightDrivingCanID,
          MotorConstants.kRearRightTurningCanID,
          SwerveModuleConstants.kBackRightChassisAngularOffset,
          false);

  // Slew rate filter variables
  private double currentRotation = 0.0;
  private double currentTranslationDir = 0.0;
  private double currentTranslationMag = 0.0;

  private SlewRateLimiter magLimiter = new SlewRateLimiter(DriveConstants.kMagnitudeSlewRate);
  private SlewRateLimiter rotLimiter = new SlewRateLimiter(DriveConstants.kRotationalSlewRate);
  private double prevTime = WPIUtilJNI.now() * 1e-6;

  SwerveGyroSimulation gyroSim = new SwerveGyroSimulation();

  SwerveDrivePoseEstimator swerveOdometry =
      new SwerveDrivePoseEstimator(
          SwerveModuleConstants.kDriveKinematics,
          getRotation2d(),
          new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            rearLeft.getPosition(),
            rearRight.getPosition()
          },
          new Pose2d());

  StructArrayPublisher<SwerveModuleState> publisher =
      NetworkTableInstance.getDefault()
          .getStructArrayTopic("Swerve", SwerveModuleState.struct)
          .publish();

  public DriveSubsystem() {
    AutoBuilder.configure(
    this::getPose,
    this::resetOdometry,
    this::getChassisSpeeds,
    (speeds, feedforwards) -> this.driveRobotRelative(speeds),
    new PPHolonomicDriveController(
        new PIDConstants(DrivePIDController.kP, DrivePIDController.kD),
        new PIDConstants(RotationPIDController.kP, RotationPIDController.kD)
        // EĞER İSTENİRSE BURAYA REPLANNING AYARI EKLENEBİLİR (Kullandığınız kütüphane sürümüne göre değişir)
    ),
    AutoConstants.kRobotConfig.get(),
    () -> {
      var alliance = DriverStation.getAlliance();
      if (alliance.isPresent()) {
        return alliance.get() == DriverStation.Alliance.Red;
      }
      return false;
    },
    this
    );
    SmartDashboard.putNumber("Move By", 0);
    if (RobotBase.isSimulation()) {
      SmartDashboard.putNumber("X position", 0);
      SmartDashboard.putNumber("Y position", 0);
    }
  }

  @Override
  public void periodic() {
    
    var pose =
        swerveOdometry.update(
            getRotation2d(),
            new SwerveModulePosition[] {
              frontLeft.getPosition(),
              frontRight.getPosition(),
              rearLeft.getPosition(),
              rearRight.getPosition()
            });
    field.setRobotPose(pose);
    field.setRobotPose(getPose()); 
    // Not: Kullandığın metoda göre m_poseEstimator.getEstimatedPosition() gibi bir şey de olabilir.

    // Vision güncellemesini geçici olarak kapattık (Hata vermemesi için)
    // updatePoseWithVision(); 

    gyroSim.updateOdometry(getModuleDesiredStates());
    SmartDashboard.putData(field);
    SmartDashboard.putNumber("Rotation", getRotation2d().getDegrees());
    SmartDashboard.putNumber("Rotation-Radians", getRotation2d().getRadians());
    SmartDashboard.putBoolean("Force Robot Oriented", forceRobotOriented);

    publisher.set(
        new SwerveModuleState[] {
          frontLeft.getState(), frontRight.getState(), rearLeft.getState(), rearRight.getState(),
        });
    
      // Cam1'den gelen tahmini konumu al
      Optional<EstimatedRobotPose> cam1Pose = localizationSubsystem.getEstimatedGlobalPoseCam1(getPose());
      // DriveSubsystem'deki odometriye ekle (Eğer veri varsa)
      addVisionMeasurement(cam1Pose);

      // Cam2'den gelen tahmini konumu al
      Optional<EstimatedRobotPose> cam2Pose = localizationSubsystem.getEstimatedGlobalPoseCam2(getPose());
      // DriveSubsystem'deki odometriye ekle (Eğer veri varsa)
      addVisionMeasurement(cam2Pose);
  }

  @Override
  public void close() {
    frontLeft.close();
    frontRight.close();
    rearLeft.close();
    rearRight.close();
    field.close();
    publisher.close();
    navX.close();
  }

  
  public void addVisionMeasurement(Optional<EstimatedRobotPose> visionPose) {
      visionPose.ifPresent(est -> {
          Pose2d estPose2d = est.estimatedPose.toPose2d();
          
          // Robotun tag'a olan uzaklığını (tahmini) hesapla (Referans olarak origin 0,0 kullanıyoruz basitçe)
          // Daha gelişmişi için kameranın hedefe olan uzaklığını est.targets'dan okuyabilirsiniz.
          // Basit bir güven metodu: X ve Y standart sapmalarını uzaklığa göre artır.
          
          // Standart Sapma: [X sapması, Y sapması, Açı sapması]
          // Değerler büyüdükçe, odometri kameraya daha AZ güvenir, tekerleklere daha ÇOK güvenir.
          double xyStdDev = 0.5; // Metre cinsinden güven (Varsayılan)
          double degStdDev = 10.0; // Derece cinsinden güven (Varsayılan)
          
          swerveOdometry.addVisionMeasurement(
              estPose2d, 
              est.timestampSeconds,
              VecBuilder.fill(xyStdDev, xyStdDev, Math.toRadians(degStdDev)) // Güven matrisini ekliyoruz
          );
      });
  }

  private Optional<Pose3d> getTagPose(int id) {
    // Hata vermemesi için her zaman boş dönüyoruz.
    return Optional.empty();
  }

  public double getDistanceToShooter() {
    // Hata vermemesi için 0 dönüyoruz.
    return 0.0;
  }

  public Rotation2d getRotationDifferenceToShooter() {
    // Hata vermemesi için 0 açı dönüyoruz.
    return new Rotation2d();
  }
  // ----------------------------------------------

  public Pose2d getPose() {
    return swerveOdometry.getEstimatedPosition();
  }

  public void setForceRobotOriented(boolean forceRobotOriented) {
    this.forceRobotOriented = forceRobotOriented;
  }

  public void toggleForceRobotOriented() {
    forceRobotOriented = !forceRobotOriented;
  }

  public boolean isForceRobotOriented() {
    return forceRobotOriented;
  }

  public void resetOdometry(Pose2d pose) {
    swerveOdometry.resetPosition(
        getRotation2d(),
        new SwerveModulePosition[] {
          frontLeft.getPosition(),
          frontRight.getPosition(),
          rearLeft.getPosition(),
          rearRight.getPosition()
        },
        pose);
  }

  public ChassisSpeeds getChassisSpeeds() {
    return SwerveModuleConstants.kDriveKinematics.toChassisSpeeds(
        frontLeft.getState(), frontRight.getState(), rearLeft.getState(), rearRight.getState());
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    var swerveModuleStates = SwerveModuleConstants.kDriveKinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(
        swerveModuleStates, DriveConstants.kMaxSpeedMetersPerSecond);

    frontLeft.setDesiredState(swerveModuleStates[0]);
    frontRight.setDesiredState(swerveModuleStates[1]);
    rearLeft.setDesiredState(swerveModuleStates[2]);
    rearRight.setDesiredState(swerveModuleStates[3]);
  }

  public Command setX() {
    return this.runOnce(this::setModulesToXFormation);
  }

  public Command drive(
      DoubleSupplier xSpeed,
      DoubleSupplier ySpeed,
      DoubleSupplier rot,
      BooleanSupplier fieldRelative,
      BooleanSupplier rateLimit) {
    return this.runEnd(
        () ->
            driveRobot(
                xSpeed.getAsDouble(),
                ySpeed.getAsDouble(),
                rot.getAsDouble(),
                fieldRelative.getAsBoolean(),
                rateLimit.getAsBoolean()),
        this::stopRobot);
  }

  public Command drive(
      DoubleSupplier xSpeed,
      DoubleSupplier ySpeed,
      DoubleSupplier rot,
      boolean fieldRelative,
      boolean rateLimit) {
    return drive(xSpeed, ySpeed, rot, () -> fieldRelative, () -> rateLimit);
  }

  public Command drive(DoubleSupplier xSpeed, DoubleSupplier ySpeed, DoubleSupplier rot) {
    return drive(xSpeed, ySpeed, rot, true, true);
  }

  public Command drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit) {
    return drive(() -> xSpeed, () -> ySpeed, () -> rot, fieldRelative, rateLimit);
  }

  public Command drive(double xSpeed, double ySpeed, double rot) {
    return drive(xSpeed, ySpeed, rot, true, true);
  }

  public Command stop() {
    return this.runOnce(this::stop);
  }

  public Command resetFieldOrientation() {
    return this.runOnce(this::zeroFieldOrientation)
        .alongWith(new PrintCommand("Zeroing Field Orientation"))
        .ignoringDisable(true);
  }

  private void stopRobot() {
    driveRobot(0, 0, 0, false, false);
  }

  public void driveRobot(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit) {
    double xSpeedCommanded;
    double ySpeedCommanded;

    if (forceRobotOriented) {
      fieldRelative = false;
    }

    if (rateLimit) {
      double inputTranslationDir = Math.atan2(ySpeed, xSpeed);
      double inputTranslationMag = Math.sqrt(Math.pow(xSpeed, 2) + Math.pow(ySpeed, 2));

      double directionSlewRate;
      if (currentTranslationMag != 0.0) {
        directionSlewRate = Math.abs(DriveConstants.kDirectionSlewRate / currentTranslationMag);
      } else {
        directionSlewRate = 500.0;
      }

      double currentTime = WPIUtilJNI.now() * 1e-6;
      double elapsedTime = currentTime - prevTime;
      double angleDif = SwerveUtils.AngleDifference(inputTranslationDir, currentTranslationDir);
      if (angleDif < 0.45 * Math.PI) {
        currentTranslationDir =
            SwerveUtils.StepTowardsCircular(
                currentTranslationDir, inputTranslationDir, directionSlewRate * elapsedTime);
        currentTranslationMag = magLimiter.calculate(inputTranslationMag);
      } else if (angleDif > 0.85 * Math.PI) {
        if (currentTranslationMag > 1e-4) {
          currentTranslationMag = magLimiter.calculate(0.0);
        } else {
          currentTranslationDir = SwerveUtils.WrapAngle(currentTranslationDir + Math.PI);
          currentTranslationMag = magLimiter.calculate(inputTranslationMag);
        }
      } else {
        currentTranslationDir =
            SwerveUtils.StepTowardsCircular(
                currentTranslationDir, inputTranslationDir, directionSlewRate * elapsedTime);
        currentTranslationMag = magLimiter.calculate(0.0);
      }
      prevTime = currentTime;

      xSpeedCommanded = currentTranslationMag * Math.cos(currentTranslationDir);
      ySpeedCommanded = currentTranslationMag * Math.sin(currentTranslationDir);
      currentRotation = rotLimiter.calculate(rot);

    } else {
      xSpeedCommanded = xSpeed;
      ySpeedCommanded = ySpeed;
      currentRotation = rot;
    }

    double xSpeedDelivered = xSpeedCommanded * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeedCommanded * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = currentRotation * DriveConstants.kMaxAngularSpeed;

    var swerveModuleStates =
        SwerveModuleConstants.kDriveKinematics.toSwerveModuleStates(
            fieldRelative
                ? ChassisSpeeds.fromFieldRelativeSpeeds(
                    xSpeedDelivered, ySpeedDelivered, rotDelivered, getFieldOrientedRotation2d())
                : new ChassisSpeeds(xSpeedDelivered, ySpeedDelivered, rotDelivered));

    setModuleStates(swerveModuleStates);
  }

  private void setModulesToXFormation() {
    frontLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
    frontRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    rearLeft.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(-45)));
    rearRight.setDesiredState(new SwerveModuleState(0, Rotation2d.fromDegrees(45)));
  }

  private void setModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    frontLeft.setDesiredState(desiredStates[0]);
    frontRight.setDesiredState(desiredStates[1]);
    rearLeft.setDesiredState(desiredStates[2]);
    rearRight.setDesiredState(desiredStates[3]);
  }

  public SwerveModuleState[] getModuleDesiredStates() {
    return new SwerveModuleState[] {
      frontLeft.getDesiredState(),
      frontRight.getDesiredState(),
      rearLeft.getDesiredState(),
      rearRight.getDesiredState()
    };
  }

  public void resetEncoders() {
    frontLeft.resetEncoders();
    rearLeft.resetEncoders();
    frontRight.resetEncoders();
    rearRight.resetEncoders();
  }

  public void zeroHeading() {
    var alliance = DriverStation.getAlliance();
    
    // Eğer ittifak verisi okunabiliyorsa ve Mavi İttifaktaysak
    if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Blue) {
        // Mavi taraf için yönü 180 derece yapıyoruz ki joystick ileri itildiğinde doğru yöne gitsin.
        // DİKKAT: Aşağıdaki satır kullandığınız Gyro markasına göre değişir!
        navX.reset();
        navX.setAngleAdjustment(180);
    } else {
        // Kırmızı ittifaktaysak (sizin düzgün çalıştığını söylediğiniz senaryo)
        // Yönü 0 derece yapıyoruz.
        navX.reset(); 
    }
  }

  public void zeroFieldOrientation() {
    fieldOrientationRotateBy = getRotation2d().unaryMinus().rotateBy(Rotation2d.fromDegrees(0));
  }

  public double getHeading() {
    return navX.getAngle();
  }

  public Rotation2d getRotation2d() {
    if (RobotBase.isSimulation() && navX.getAngle() == 0) {
      return gyroSim.getRotation2d();
    }
    return navX.getRotation2d();
  }

  public double getTurnRate() {
    return navX.getRate();
  }

  private Rotation2d getFieldOrientedRotation2d() {
    return getRotation2d().rotateBy(fieldOrientationRotateBy);
  }

  public void setSimulatedGyroAngle(double angle) {
    gyroSim.setAngle(angle);
  }
  
}
