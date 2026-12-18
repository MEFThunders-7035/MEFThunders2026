/*
package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.RelativeEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.List;

public class NotUsedSimpleTurretSubsystem extends SubsystemBase {

  //Turret constants
  private static final int TURRET_ID = 23;        
  private static final int TARGET_ID_1 = 9; 
  private static final int TARGET_ID_2 = 10;
  private static final double SCAN_SPEED = 0.10; 
  
  // Taretin sınırları (Encoder tur sayısı cinsinden)
  // NOT: Bu değerleri robot üzerinde test ederek değiştirmeniz gerekecek!
  // Taret dişli oranınıza göre 90 derece dönüş için gereken motor turu değişir.
  // Başlangıç için tahmini değerler verdim.
  private static final double LEFT_LIMIT = -7.5; // Sola maksimum dönüş sınırı
  private static final double RIGHT_LIMIT = 7.5; // Sağa maksimum dönüş sınırı
 
  private final SparkMax motor;
  private final RelativeEncoder encoder; // Motorun pozisyonunu okumak için
  
  private boolean isSearchActive = false; 
  private double currentSearchDirection = 1.0; // 1.0 sağa, -1.0 sola dönüş demek

  public NotUsedSimpleTurretSubsystem() {
    motor = new SparkMax(TURRET_ID, MotorType.kBrushless);
    
    // Encoder'ı tanımlıyoruz
    encoder = motor.getEncoder();
    
    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake); 
    motor.configure(config, SparkMax.ResetMode.kResetSafeParameters, SparkMax.PersistMode.kPersistParameters);
    
    // Robot her açıldığında mevcut pozisyonu 0 (Merkez) olarak kabul et
    encoder.setPosition(0);
  }

  public void toggleSearch() {
      isSearchActive = !isSearchActive;
  }

  @Override
  public void periodic() {
    SmartDashboard.putBoolean("Turret/Sistem_Aktif", isSearchActive);
    
    // Encoder pozisyonunu Dashboard'a yazdır (Limitleri ayarlamanız için çok önemli!)
    double currentPosition = encoder.getPosition();
    SmartDashboard.putNumber("Turret/Mevcut_Pozisyon", currentPosition);

    // 1. Tag ID'lerini al
    List<Integer> visibleTags = PhotonCameraSystem.getTrackedTargetsIDs();
    SmartDashboard.putString("Turret/Gorulen_Taglar", visibleTags.toString());

    // 2. Eğer sistem kapalıysa motoru durdur
    if (!isSearchActive) {
        motor.set(0);
        return; 
    }

    // 3. --- LİMİTLİ ARAMA MANTIĞI ---
    boolean hasTarget9 = visibleTags.contains(TARGET_ID_1);
    boolean hasTarget10 = visibleTags.contains(TARGET_ID_2);
    
    if (hasTarget9 && hasTarget10) {
        // İkisini de gördü -> DUR 
        motor.set(0); 
        SmartDashboard.putString("Turret/Durum", "HEDEF BULUNDU (DURUYOR)");
    } else {
        // Hedef yok -> LİMİTLER İÇİNDE TARAMA YAP
        
        // Sınır kontrolü yapıp yön değiştirme
        if (currentPosition >= RIGHT_LIMIT) {
            // Sağ limite ulaştıysak yönü sola (-1.0) çevir
            currentSearchDirection = -1.0;
        } else if (currentPosition <= LEFT_LIMIT) {
            // Sol limite ulaştıysak yönü sağa (1.0) çevir
            currentSearchDirection = 1.0;
        }

        // Hızı dönüş yönüyle çarparak motoru sür
        motor.set(SCAN_SPEED * currentSearchDirection); 
        SmartDashboard.putString("Turret/Durum", "ARANIYOR (Limitli)");
    }
  }
}
*/