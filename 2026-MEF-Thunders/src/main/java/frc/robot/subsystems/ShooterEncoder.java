package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * ShooterEncoder
 *
 * Tek turluk DutyCycleEncoder kullanarak, en dipten en tepeye 2 tam tur (720°)
 * dönen mil üzerinden çoklu tur takibi (multi-turn tracking) yapar ve shooter'ın
 * gerçek fiziksel açısını (0° - 40°) kesintisiz hesaplar.
 */
public class ShooterEncoder extends SubsystemBase {

    private final DutyCycleEncoder absoluteEncoder;

    // =========================================================================
    // --- KALİBRASYON VE ORAN AYARLARI ---
    // =========================================================================

    // Shooter en altta dururken SmartDashboard'daki "Raw Absolute Value" değerini buraya yazın.
    // (Daha önce -1° okuyordu; 0.2 yerine ~0.197 civarı olacaktır, SmartDashboard'dan net okuyun)
    private final double ABSOLUTE_OFFSET = 0.167;

    // Shooter yukarı kalkarken açı EKSİYE gidiyorsa bunu 'true' yapın
    private final boolean INVERT_ENCODER = false;

    // Mekanik Oran: Mil en dipten en tepeye kaç tam tur atıyor?
    private final double SHAFT_TURNS_FULL_TRAVEL = 2.0;

    // Shooter'ın mekanik olarak kalktığı maksimum gerçek açı (Derece)
    // Not: Eğer ShooterSubsystem'de doğrudan mil açısı (0-720°) kullanmak isterseniz
    // burayı 720.0 yapıp ShooterSubsystem'deki PIVOT_MAX_ANGLE değerini de 720.0 yapabilirsiniz.
    private final double PHYSICAL_MAX_ANGLE_DEGREES = 38.0;

    // 1 mil turunun kaç fiziksel dereceye denk geldiği (38° / 2 tur = 19°/tur)
    private final double DEGREES_PER_SHAFT_ROTATION =
        PHYSICAL_MAX_ANGLE_DEGREES / SHAFT_TURNS_FULL_TRAVEL;

    // =========================================================================
    // --- ÇOKLU TUR TAKİP DEĞİŞKENLERİ ---
    // =========================================================================

    private boolean isInitialized = false;
    private double lastRawValue = 0.0;
    private double totalShaftRotations = 0.0;

    public ShooterEncoder() {
        absoluteEncoder = new DutyCycleEncoder(2);
        absoluteEncoder.setAssumedFrequency(975.6);
    }

    /**
     * DIO 2 portundaki encoder'dan sağlıklı sinyal gelip gelmediğini kontrol eder.
     */
    public boolean isConnected() {
        return absoluteEncoder.isConnected();
    }

    /**
     * Toplam mil turunu günceller. Her 20 ms'de bir (periodic) çağrılır.
     * 0.0 <-> 1.0 geçişlerini algılayarak tur sayısını kesintisiz artırır/azaltır.
     */
    private void updateMultiTurnTracking() {
        if (!isConnected()) {
            return;
        }

        double currentRaw = absoluteEncoder.get();
        if (Double.isNaN(currentRaw)) {
            return;
        }

        // Robot ilk açıldığında başlangıç konumunu (-0.5 ile +0.5 tur arasında) kaydet
        if (!isInitialized) {
            double initialOffset = currentRaw - ABSOLUTE_OFFSET;
            if (initialOffset > 0.5) {
                initialOffset -= 1.0;
            } else if (initialOffset < -0.5) {
                initialOffset += 1.0;
            }

            if (INVERT_ENCODER) {
                initialOffset = -initialOffset;
            }

            totalShaftRotations = initialOffset;
            lastRawValue = currentRaw;
            isInitialized = true;
            return;
        }

        // Bir önceki döngüden (20 ms önce) bu yana milin ne kadar döndüğünü hesapla
        double delta = currentRaw - lastRawValue;

        // 1.0'dan 0.0'a ileri geçiş (Tur tamamlama)
        if (delta < -0.5) {
            delta += 1.0;
        }
        // 0.0'dan 1.0'a geri geçiş
        else if (delta > 0.5) {
            delta -= 1.0;
        }

        if (INVERT_ENCODER) {
            delta = -delta;
        }

        totalShaftRotations += delta;
        lastRawValue = currentRaw;
    }

    /**
     * Shooter'ın gerçek fiziksel açısını derece cinsinden döndürür (0° - 40°).
     */
    public double getShooterAngleDegrees() {
        if (!isConnected() || !isInitialized) {
            return 0.0;
        }
        return totalShaftRotations * DEGREES_PER_SHAFT_ROTATION;
    }

    /**
     * Gerekirse yazılımsal olarak mevcut konumu 0 derece kabul eder.
     */
    public void zeroEncoder() {
        totalShaftRotations = 0.0;
    }

    @Override
    public void periodic() {
        updateMultiTurnTracking();

        SmartDashboard.putBoolean("Shooter/Encoder Connected", isConnected());
        SmartDashboard.putNumber("Shooter/Total Shaft Turns", totalShaftRotations);
        SmartDashboard.putNumber("Shooter/Angle Degrees", getShooterAngleDegrees());
        SmartDashboard.putNumber("Shooter/Raw Absolute Value", absoluteEncoder.get());
    }
}