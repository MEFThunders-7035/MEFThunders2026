package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.DoubleSupplier;

/**
 * IntakeSubsystem (Kraken Dahili Sensörü ile Motor Turu Tabanlı Kontrol)
 *
 * - Harici IntakeEncoder kullanılmaz; tüm hareket Kraken X60'ın kendi
 *   dahili PositionVoltage kontrolcüsüyle doğrudan motor turu üzerinden yapılır.
 * - Robot açıldığında intake tamamen içeride (0.0 tur) kabul edilir.
 */
public class IntakeSubsystem extends SubsystemBase {

    // =========================================================================
    // --- AYARLANABİLİR DEĞERLER (KRAKEN ID 30 - MOTOR TURU CİNSİNDEN) ---
    // =========================================================================

    // 1. TUR HEDEFLERİ (Motor Rotor Turu):
    // İlk testte Robot Disabled iken intake'i elle dışarı tamamen açın ve
    // SmartDashboard'daki "Intake/Motor Rotor Rotations" değerini DEPLOYED_TURNS'e yazın.
    private final double RETRACTED_TURNS = 0.0;   // Tamamen içeride (başlangıç noktası)
    private final double DEPLOYED_TURNS = 9.2;   // Tamamen dışarıda (ölçüp güncelleyin)
    private final double TOLERANCE_TURNS = 0.3;   // Hedefe ulaşıldı sayılma payı

    // 2. HIZ VE GÜVENLİK LİMİTLERİ:
    private final double AUTO_TURNS_PER_SECOND = 4.0;   // Deploy/Retract rampa hızı (10 tur ~ 2.5 sn)
    private final double MANUAL_TURNS_PER_SECOND = 4.0; // Joystick kontrol hızı (tur/sn)
    private final double MAX_PIVOT_VOLTAGE = 6.0;       // Güvenli maksimum voltaj (gerekirse 6.0 yapın)
    private final double JOYSTICK_DEADBAND = 0.15;

    // 3. KRAKEN DAHİLİ PID KAZANÇLARI (Slot 0 - 1 motor turu hatası başına Volt):
    // Hedefe varmadan yavaşlayıp kalıyorsa KRAKEN_kP değerini 0.5'er artırın.
    private final double KRAKEN_kP = 2.0;
    private final double KRAKEN_kD = 0.05;
    private final double KRAKEN_kS = 0.15;

    // =========================================================================
    // --- MOTORLAR VE KONTROL NESNELERİ ---
    // =========================================================================

    public final TalonFX pivotMotor;   // Mekanizmayı indirip kaldıran motor (ID 30)
    private final TalonFX rollerMotor; // Topu/Objeyi içeri çeken motor (ID 31)

    // Kraken içinde 1000 Hz çalışan konum kontrol isteği
    private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);

    // Anlık takip edilen hedef motor turu
    private double targetTurns = RETRACTED_TURNS;

    /**
     * @param intakeEncoder Artık kullanılmıyor; RobotContainer.java'nın hata vermemesi için korundu.
     */
    public IntakeSubsystem(IntakeEncoder intakeEncoder) {
        pivotMotor = new TalonFX(30);
        rollerMotor = new TalonFX(31);

        // --- PIVOT (ID 30) KRAKEN AYARLARI ---
        TalonFXConfiguration pivotConfig = new TalonFXConfiguration();
        pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        // Intake dışarı açılırken tur sayısı EKSİYE gidiyorsa Clockwise_Positive yapın
        pivotConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        Slot0Configs slot0 = new Slot0Configs();
        slot0.kP = KRAKEN_kP;
        slot0.kD = KRAKEN_kD;
        slot0.kS = KRAKEN_kS;
        pivotConfig.Slot0 = slot0;

        // Donanımsal voltaj ve akım koruması
        pivotConfig.Voltage.PeakForwardVoltage = MAX_PIVOT_VOLTAGE;
        pivotConfig.Voltage.PeakReverseVoltage = -MAX_PIVOT_VOLTAGE;
        pivotConfig.CurrentLimits.StatorCurrentLimit = 40.0;
        pivotConfig.CurrentLimits.StatorCurrentLimitEnable = true;

        // Kraken dahili alt/üst tur limitleri
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = RETRACTED_TURNS;
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = DEPLOYED_TURNS;

        pivotMotor.getConfigurator().apply(pivotConfig);

        // Robot açıldığında intake tamamen içeride kabul edilerek 0.0 tur sıfırlanır
        pivotMotor.setPosition(RETRACTED_TURNS);

        // --- ROLLER (ID 31) KRAKEN AYARLARI (DOKUNULMADI) ---
        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        rollerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        rollerConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = 0.5;
        rollerMotor.getConfigurator().apply(rollerConfig);
    }

    // =========================================================================
    // --- TUR OKUMA VE TEMEL KONTROL METOTLARI ---
    // =========================================================================

    public double getPivotTurns() {
        return pivotMotor.getPosition().getValueAsDouble();
    }

    public void zeroPivotPosition() {
        pivotMotor.setPosition(RETRACTED_TURNS);
        targetTurns = RETRACTED_TURNS;
    }

    private void sendPositionToKraken(double turns) {
        double clamped = MathUtil.clamp(turns, RETRACTED_TURNS, DEPLOYED_TURNS);
        pivotMotor.setControl(positionRequest.withPosition(clamped));
    }

    // --- TOGGLE İÇİN DURUM KONTROLÜ ---
    public boolean isIntakeDeployed() {
        return getPivotTurns() > (DEPLOYED_TURNS / 2.0);
    }

    // --- MANUEL PIVOT KONTROLÜ (Tur Rampa Kontrolü) ---
    public void manualPivot(double turnsPerSecond) {
        targetTurns = MathUtil.clamp(
            targetTurns + (turnsPerSecond * 0.02),
            RETRACTED_TURNS,
            DEPLOYED_TURNS
        );
        sendPositionToKraken(targetTurns);
    }

    public void stopPivot() {
        targetTurns = MathUtil.clamp(getPivotTurns(), RETRACTED_TURNS, DEPLOYED_TURNS);
        sendPositionToKraken(targetTurns);
    }

    // =========================================================================
    // --- JOYSTICK KOMUTU ---
    // =========================================================================

    public Command joystickPivotCommand(DoubleSupplier speedSupplier) {
        return this.run(() -> {
            double joystickValue = speedSupplier.getAsDouble();
            double adjustedInput = MathUtil.applyDeadband(joystickValue, JOYSTICK_DEADBAND);

            if (adjustedInput != 0.0) {
                double deltaTurns = -adjustedInput * MANUAL_TURNS_PER_SECOND * 0.02;
                targetTurns = MathUtil.clamp(
                    targetTurns + deltaTurns,
                    RETRACTED_TURNS,
                    DEPLOYED_TURNS
                );
            }

            // Kolu bıraktığınızda mod değişmeden son tur değerinde kilitli kalır
            sendPositionToKraken(targetTurns);
        }).withName("Intake Joystick Control");
    }

    // =========================================================================
    // --- RAMPALI DEPLOY / RETRACT HAREKET METODU ---
    // =========================================================================

    private Command movePivotToPosition(double targetPos) {
        Timer stallTimer = new Timer();
        double[] lastTurns = new double[1];
        double[] rampedTarget = new double[1];
        boolean[] hitStall = new boolean[1];

        return Commands.runOnce(() -> {
            double startTurns = getPivotTurns();
            stallTimer.restart();
            lastTurns[0] = startTurns;
            rampedTarget[0] = startTurns;
            hitStall[0] = false;
            targetTurns = startTurns;
        }).andThen(
            this.runEnd(
                () -> {
                    double currentTurns = getPivotTurns();

                    // 1. SIKIŞMA (STALL) KONTROLÜ
                    if (Math.abs(currentTurns - lastTurns[0]) > 0.1) {
                        stallTimer.restart();
                        lastTurns[0] = currentTurns;
                    }

                    // 2. HEDEFİ ADIM ADIM KAYDIR
                    double maxStep = AUTO_TURNS_PER_SECOND * 0.02;
                    if (rampedTarget[0] < targetPos) {
                        rampedTarget[0] = Math.min(rampedTarget[0] + maxStep, targetPos);
                    } else if (rampedTarget[0] > targetPos) {
                        rampedTarget[0] = Math.max(rampedTarget[0] - maxStep, targetPos);
                    }

                    targetTurns = rampedTarget[0];
                    sendPositionToKraken(targetTurns);

                    SmartDashboard.putNumber("Intake/Ramped Target Turns", rampedTarget[0]);
                },
                () -> {
                    // Sıkıştıysa veya komut yarıda kesildiyse olduğu yerde tut;
                    // hedefe vardıysa hedef turda kilitle
                    if (hitStall[0] || Math.abs(targetPos - getPivotTurns()) > TOLERANCE_TURNS) {
                        targetTurns = MathUtil.clamp(getPivotTurns(), RETRACTED_TURNS, DEPLOYED_TURNS);
                    } else {
                        targetTurns = MathUtil.clamp(targetPos, RETRACTED_TURNS, DEPLOYED_TURNS);
                    }
                    sendPositionToKraken(targetTurns);
                }
            )
            .until(() -> {
                boolean isAtTarget = Math.abs(targetPos - getPivotTurns()) <= TOLERANCE_TURNS;
                hitStall[0] = !isAtTarget && stallTimer.hasElapsed(0.45);
                return isAtTarget || hitStall[0];
            })
        );
    }

    // --- DEPLOY VE RETRACT KOMUTLARI ---
    public Command deployIntakeCommand() {
        return movePivotToPosition(DEPLOYED_TURNS);
    }

    public Command retractIntakeCommand() {
        return movePivotToPosition(RETRACTED_TURNS);
    }

    // --- ROLLER KOMUTLARI ---
    public Command runIntakeCommand() {
        return this.runOnce(() -> rollerMotor.set(0.70));
    }

    public Command stopIntakeCommand() {
        return this.runOnce(() -> rollerMotor.set(0.0));
    }

    // --- KOMBİNE KOMUTLAR ---
    public Command deployAndRunCommand() {
        return deployIntakeCommand().andThen(runIntakeCommand());
    }

    public Command stopAndRetractCommand() {
        return stopIntakeCommand().andThen(retractIntakeCommand());
    }

    // Basılı tutulduğu sürece sadece roller'ı döndürür, bırakınca durdurur.
    // "this" yerine "Commands.startEnd" kullanıldığı için pivot (deploy/retract) komutunu kesmez.
    public Command runRollerWhileHeldCommand() {
        return Commands.startEnd(
            () -> rollerMotor.set(0.70),
            () -> rollerMotor.set(0.0)
        ).withName("Run Roller While Held");
    }

    @Override
    public void periodic() {
        // Robot Disable iken hedefi mevcut tura eşitle ki Enable anında kıpırdamasın
        if (!DriverStation.isEnabled()) {
            targetTurns = MathUtil.clamp(getPivotTurns(), RETRACTED_TURNS, DEPLOYED_TURNS);
        }

        SmartDashboard.putNumber("Intake/Motor Rotor Rotations", getPivotTurns());
        SmartDashboard.putNumber("Intake/Target Turns", targetTurns);
        SmartDashboard.putBoolean("Intake/Is Deployed", isIntakeDeployed());
        SmartDashboard.putNumber("Intake/Pivot Voltage", pivotMotor.getMotorVoltage().getValueAsDouble());
        SmartDashboard.putNumber("Intake/Pivot Velocity", pivotMotor.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("Intake/Stator Current", pivotMotor.getStatorCurrent().getValueAsDouble());
    }
}