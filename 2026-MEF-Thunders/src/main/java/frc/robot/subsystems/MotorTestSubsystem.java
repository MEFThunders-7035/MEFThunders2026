package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class MotorTestSubsystem extends SubsystemBase {

    // Test edilecek motor (ID'sini kendi SparkMax'inize göre değiştirin, ben 13 yazdım)
    private final SparkMax testMotor;
    
    // Güvenli test hızı (%30 güç)
    private final double TEST_SPEED = 1; 

    public MotorTestSubsystem() {
        // Motoru tanımla
        testMotor = new SparkMax(99, MotorType.kBrushless);
        
        // REVLib 2026 gereği hataları temizle
        testMotor.clearFaults();
        
        // Varsayılan, tertemiz bir konfigürasyon oluştur ve motora uygula
        SparkMaxConfig config = new SparkMaxConfig();
        testMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    // --- TEMEL METOTLAR ---
    public void runMotor() {
        testMotor.set(TEST_SPEED);
    }

    public void stopMotor() {
        testMotor.set(0.0);
    }

    // --- BUTONA ATANACAK KOMUT ---
    public Command testMotorCommand() {
        return this.runEnd(
            () -> runMotor(),  // Butona basıldığında çalışır
            () -> stopMotor()  // Buton bırakıldığında durur
        );
    }

    @Override
    public void periodic() {
        // Test aşamasında burası boş kalabilir
    }
}