package frc.robot.commands;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class FeederCommand extends SubsystemBase {

    // Test edilecek motor (ID'sini kendi SparkMax'inize göre değiştirin, ben 13 yazdım)
    private final SparkMax feederMotor;
    
    // Güvenli test hızı (%30 güç)
    private final double TEST_SPEED = 0.5; 

    public FeederCommand() {
        // Motoru tanımla
        feederMotor = new SparkMax(21, MotorType.kBrushless);
        
        // REVLib 2026 gereği hataları temizle
        feederMotor.clearFaults();
        
        // Varsayılan, tertemiz bir konfigürasyon oluştur ve motora uygula
        SparkMaxConfig config = new SparkMaxConfig();
        feederMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    // --- TEMEL METOTLAR ---
    public void runFeeder() {
        feederMotor.set(TEST_SPEED);
    }

    public void stopFeeder() {
        feederMotor.set(0.0);
    }

    // --- BUTONA ATANACAK KOMUT ---
    public Command runFeederCommand() {
        return this.runEnd(
            () -> runFeeder(),  // Butona basıldığında çalışır
            () -> stopFeeder()  // Buton bırakıldığında durur
        );
    }

    @Override
    public void periodic() {
        // Test aşamasında burası boş kalabilir
    }
}