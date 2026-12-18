package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeEncoder extends SubsystemBase { 
  
  private final DutyCycleEncoder absoluteEncoder;
  
  // Mekanizma tam İÇERİDE (retracted) iken Shuffleboard'da okuduğunuz RAW değeri buraya yazın.
  private final double ABSOLUTE_OFFSET = 0.08; 

  public IntakeEncoder() {
    absoluteEncoder = new DutyCycleEncoder(1); 
    absoluteEncoder.setAssumedFrequency(975.6); // WPILib çökme önlemi
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Intake/Raw Absolute", absoluteEncoder.get());
    SmartDashboard.putNumber("Intake/Net Position", getPosition());
  }

  // 0.0 ile 1.0 arası net pozisyonu verir (Rollover korumalı)
  public double getPosition() {
    double rawValue = absoluteEncoder.get();
    
    // Sensör koparsa robotu korumak için
    if(Double.isNaN(rawValue)) {
        return 0.0; 
    }

    double pos = rawValue - ABSOLUTE_OFFSET;
    
    // --- ROLLOVER (SIFIR NOKTASI GEÇİŞİ) KORUMASI ---
    // Değeri -0.5 ile +0.5 aralığına zorlar. 
    // Böylece 0.0'ın hemen altına indiğinde 0.99 yerine -0.01 verir.
    if (pos > 0.5) {
        pos -= 1.0;
    } else if (pos < -0.5) {
        pos += 1.0;
    }

    return pos;
  }
}