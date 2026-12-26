package frc.robot.subsystems;

// REV Robotics (NEO / SparkMax) kütüphaneleri
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;

// CTRE Phoenix 6 (Kraken X60 / TalonFX) kütüphaneleri
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.GravityTypeValue;

// WPILib kütüphaneleri
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.DoubleSupplier;

/**
 * ShooterSubsystem (Kraken Dahili Konum Kontrolü - Oransal & Ara Açıda Sabitlenen)
 */
public class ShooterSubsystem extends SubsystemBase {

    // =========================================================================
    // --- KALİBRASYON VE AYARLANABİLİR SABİTLER ---
    // =========================================================================

    // 1. AÇI SINIRLARI (Derece) — GEAR_RATIO hesabından ÖNCE tanımlanmalıdır
    private final double PIVOT_MIN_ANGLE = 0.0;
    private final double PIVOT_MAX_ANGLE = 30.0;
    private final double PIVOT_TOLERANCE_DEGREES = 1.5;

    // 2. REDÜKSİYON ORANI:
    // Eksik kalırsa 1'er artırın, fazla giderse SmartDashboard'daki
    // "Shooter/Motor Rotor Rotations" değerini yazın.
    private final double ROTOR_TURNS_FOR_MAX_ANGLE = 7.5;
    private final double GEAR_RATIO = ROTOR_TURNS_FOR_MAX_ANGLE * (360.0 / PIVOT_MAX_ANGLE);

    // 3. HAREKET HIZI, VOLTAJ LİMİTİ VE ÖLÜ BÖLGE:
    private final double PIVOT_SPEED_DEG_PER_SECOND = 15.0;
    private final double MAX_PIVOT_VOLTAGE = 8.0;
    private final double JOYSTICK_DEADBAND = 0.2;

    // 4. KRAKEN DAHİLİ PID VE YERÇEKİMİ KAZANÇLARI (Slot 0):
    // Bıraktığınızda biraz kayıyorsa KRAKEN_kP değerini 60.0 - 80.0 arasına çıkarın.
    private final double KRAKEN_kP = 80.0;
    private final double KRAKEN_kD = 0.5;
    private final double KRAKEN_kS = 0.1;
    private final double KRAKEN_kG = 0.15;

    // 5. FLYWHEEL HIZLARI:
    private final double SHOOT_SPEED = -0.3;
    private final double REVERSE_SPEED = 0.3;

    // =========================================================================
    // --- DONANIM VE KONTROL NESNELERİ ---
    // =========================================================================

    private final SparkMax neoTopLeft;
    private final SparkMax neoTopRight;
    private final SparkMax neoBottomLeft;
    private final SparkMax neoBottomRight;

    private final TalonFX krakenPivot;
    private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);

    private final ShooterEncoder shooterEncoder;
    private final DriveSubsystem driveSubsystem;

    private boolean isAutoAimEnabled = false;
    private double targetAngleDegrees = PIVOT_MIN_ANGLE;
    private double goalAngleDegrees = PIVOT_MIN_ANGLE;
    private boolean isRedAlliance = false;

    private final Translation2d BLUE_HUB_LOCATION = new Translation2d(0.0, 5.5);
    private final Translation2d Red_Hub_Location = new Translation2d(16.54, 5.5);
    private final InterpolatingDoubleTreeMap distanceToAngleMap = new InterpolatingDoubleTreeMap();

    public ShooterSubsystem(ShooterEncoder shooterEncoder, DriveSubsystem driveSubsystem) {
        this.shooterEncoder = shooterEncoder;
        this.driveSubsystem = driveSubsystem;

        // --- 1. KRAKEN PIVOT YAPILANDIRMASI (CAN ID: 40) ---
        krakenPivot = new TalonFX(40);
        TalonFXConfiguration krakenConfig = new TalonFXConfiguration();

        krakenConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        krakenConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        krakenConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        Slot0Configs slot0 = new Slot0Configs();
        slot0.kP = KRAKEN_kP;
        slot0.kD = KRAKEN_kD;
        slot0.kS = KRAKEN_kS;
        slot0.kG = KRAKEN_kG;
        slot0.GravityType = GravityTypeValue.Arm_Cosine;
        krakenConfig.Slot0 = slot0;

        krakenConfig.Voltage.PeakForwardVoltage = MAX_PIVOT_VOLTAGE;
        krakenConfig.Voltage.PeakReverseVoltage = -MAX_PIVOT_VOLTAGE;
        krakenConfig.CurrentLimits.StatorCurrentLimit = 40.0;
        krakenConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        krakenConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        krakenConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = PIVOT_MIN_ANGLE / 360.0;
        krakenConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        krakenConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = PIVOT_MAX_ANGLE / 360.0;

        krakenPivot.getConfigurator().apply(krakenConfig);
        krakenPivot.setPosition(0.0);

        // --- 2. MESAFE - AÇI TABLOSU ---
        distanceToAngleMap.put(1.5, 25.0);
        distanceToAngleMap.put(2.0, 23.0);
        distanceToAngleMap.put(2.5, 20.0);
        distanceToAngleMap.put(3.0, 17.5);
        distanceToAngleMap.put(4.0, 14.0);

        // --- 3. NEO FLYWHEELS (CAN ID: 41-44) ---
        neoTopLeft = new SparkMax(41, MotorType.kBrushless);
        neoTopRight = new SparkMax(42, MotorType.kBrushless);
        neoBottomLeft = new SparkMax(43, MotorType.kBrushless);
        neoBottomRight = new SparkMax(44, MotorType.kBrushless);

        SparkMaxConfig configForward = new SparkMaxConfig();
        configForward.inverted(false);

        SparkMaxConfig configInverted = new SparkMaxConfig();
        configInverted.inverted(true);

        neoTopLeft.configure(configForward, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        neoBottomLeft.configure(configForward, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        neoTopRight.configure(configInverted, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        neoBottomRight.configure(configInverted, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    // =========================================================================
    // --- AÇI OKUMA VE KONTROL METOTLARI ---
    // =========================================================================

    public double getPivotAngleDegrees() {
        return krakenPivot.getPosition().getValueAsDouble() * 360.0;
    }

    public void zeroPivotPosition() {
        krakenPivot.setPosition(0.0);
        targetAngleDegrees = 0.0;
        goalAngleDegrees = 0.0;
    }

    public Translation2d getTargetHubLocation() {
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
            isRedAlliance = alliance.get() == DriverStation.Alliance.Red;
        }
        return isRedAlliance ? Red_Hub_Location : BLUE_HUB_LOCATION;
    }

    public boolean isAtTargetAngle() {
        if (!isAutoAimEnabled) return false;
        return Math.abs(getPivotAngleDegrees() - goalAngleDegrees) <= PIVOT_TOLERANCE_DEGREES;
    }

    public void runFlywheels(double speed) {
        neoTopLeft.set(speed);
        neoTopRight.set(speed);
        neoBottomLeft.set(speed);
        neoBottomRight.set(speed);
    }

    public void testMotor(double speed) {
        neoTopLeft.set(0.3);
    }

    public void stopFlywheels() {
        runFlywheels(0.0);
    }

    private double calculateAngleFromDistance(double distanceMeters) {
        double angle = distanceToAngleMap.get(distanceMeters);
        return MathUtil.clamp(angle, PIVOT_MIN_ANGLE, PIVOT_MAX_ANGLE);
    }

    private void sendPositionToKraken(double angleDegrees) {
        double clamped = MathUtil.clamp(angleDegrees, PIVOT_MIN_ANGLE, PIVOT_MAX_ANGLE);
        double targetMechanismRotations = clamped / 360.0;
        krakenPivot.setControl(positionRequest.withPosition(targetMechanismRotations));
    }

    public void setPivotAngle(double angleDegrees) {
        double clamped = MathUtil.clamp(angleDegrees, PIVOT_MIN_ANGLE, PIVOT_MAX_ANGLE);
        goalAngleDegrees = clamped;
        targetAngleDegrees = clamped;
        sendPositionToKraken(clamped);
    }

    public void stopPivot() {
        double current = MathUtil.clamp(getPivotAngleDegrees(), PIVOT_MIN_ANGLE, PIVOT_MAX_ANGLE);
        goalAngleDegrees = current;
        targetAngleDegrees = current;
        sendPositionToKraken(current);
    }

    public void prepareToShootFromDistance(double distanceMeters) {
        if (isAutoAimEnabled) {
            setPivotAngle(calculateAngleFromDistance(distanceMeters));
        }
    }

    // =========================================================================
    // --- WPILIB KOMUTLARI ---
    // =========================================================================

    public Command manualPivotUpCommand() {
        return this.run(() -> {
            targetAngleDegrees = MathUtil.clamp(
                targetAngleDegrees + (PIVOT_SPEED_DEG_PER_SECOND * 0.02),
                PIVOT_MIN_ANGLE,
                PIVOT_MAX_ANGLE
            );
            goalAngleDegrees = targetAngleDegrees;
            sendPositionToKraken(targetAngleDegrees);
        }).withName("Manuel Pivot Up");
    }

    public Command manualPivotDownCommand() {
        return this.run(() -> {
            targetAngleDegrees = MathUtil.clamp(
                targetAngleDegrees - (PIVOT_SPEED_DEG_PER_SECOND * 0.02),
                PIVOT_MIN_ANGLE,
                PIVOT_MAX_ANGLE
            );
            goalAngleDegrees = targetAngleDegrees;
            sendPositionToKraken(targetAngleDegrees);
        }).withName("Manuel Pivot Down");
    }

    public Command runShooterCommand() {
        return this.runEnd(() -> this.runFlywheels(SHOOT_SPEED), this::stopFlywheels)
            .withName("Run Shooter");
    }

    public Command reverseShooterCommand() {
        return this.runEnd(() -> this.runFlywheels(REVERSE_SPEED), this::stopFlywheels)
            .withName("Reverse Shooter");
    }

    public Command autoAimCommand() {
        return this.startEnd(
            () -> isAutoAimEnabled = true,
            () -> isAutoAimEnabled = false
        ).withName("Auto Aim");
    }

    public Command aimAndShootCommand() {
        return this.runEnd(
            () -> {
                this.runFlywheels(SHOOT_SPEED);
                isAutoAimEnabled = true;
            },
            () -> {
                this.stopFlywheels();
                isAutoAimEnabled = false;
            }
        ).withName("Aim And Shoot");
    }

    public Command testAimCommand() {
        return this.run(() -> setPivotAngle(30.0)).withName("Test Aim Command");
    }

    public Command testShooterMotorCommand() {
        return this.run(() -> testMotor(0.3)).withName("Test Motor Command");
    }

    /**
     * Sağ Joystick Kontrolü (Oransal Hız + Ara Açıda Sabit Tutma):
     * - Kolu az iterseniz yavaş, tam iterseniz PIVOT_SPEED_DEG_PER_SECOND hızında hareket eder.
     * - Kolu bıraktığınızda en üste/en alta gitmez; o anki ara açıda sabit kalır.
     */
    public Command joystickPivotCommand(DoubleSupplier speedSupplier) {
        return this.run(() -> {
            if (isAutoAimEnabled) return;

            double joystickValue = speedSupplier.getAsDouble();
            SmartDashboard.putNumber("Shooter/Joystick Value", joystickValue);

            double adjustedInput = MathUtil.applyDeadband(joystickValue, JOYSTICK_DEADBAND);

            if (adjustedInput != 0.0) {
                double deltaDegrees = -adjustedInput * PIVOT_SPEED_DEG_PER_SECOND * 0.02;
                targetAngleDegrees = MathUtil.clamp(
                    targetAngleDegrees + deltaDegrees,
                    PIVOT_MIN_ANGLE,
                    PIVOT_MAX_ANGLE
                );
            }

            goalAngleDegrees = targetAngleDegrees;
            sendPositionToKraken(targetAngleDegrees);
        }).withName("Joystick Pivot Control");
    }

    // =========================================================================
    // --- PERİYODİK DÖNGÜ ---
    // =========================================================================

    @Override
    public void periodic() {
        if (!DriverStation.isEnabled()) {
            double current = MathUtil.clamp(getPivotAngleDegrees(), PIVOT_MIN_ANGLE, PIVOT_MAX_ANGLE);
            targetAngleDegrees = current;
            goalAngleDegrees = current;
        }

        Pose2d currentPose = driveSubsystem.getPose();
        if (currentPose != null) {
            Translation2d targetHub = getTargetHubLocation();
            double distanceToHub = currentPose.getTranslation().getDistance(targetHub);

            if (isAutoAimEnabled) {
                setPivotAngle(calculateAngleFromDistance(distanceToHub));
            }

            SmartDashboard.putNumber("Shooter/Distance To Hub", distanceToHub);
        }

        SmartDashboard.putNumber("Shooter/Current Angle (Deg)", getPivotAngleDegrees());
        SmartDashboard.putNumber("Shooter/Target Angle (Deg)", targetAngleDegrees);
        SmartDashboard.putNumber("Shooter/Goal Angle (Deg)", goalAngleDegrees);
        SmartDashboard.putNumber("Shooter/Motor Rotor Rotations", krakenPivot.getRotorPosition().getValueAsDouble());
        SmartDashboard.putNumber("Shooter/Applied Voltage", krakenPivot.getMotorVoltage().getValueAsDouble());
        SmartDashboard.putBoolean("Shooter/Is Auto Aiming", isAutoAimEnabled);
    }
}