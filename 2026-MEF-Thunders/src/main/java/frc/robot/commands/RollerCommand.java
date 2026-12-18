package frc.robot.commands;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.ResetMode;
import com.revrobotics.PersistMode;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class RollerCommand extends SubsystemBase {

    // Test edilecek motor (ID'sini kendi SparkMax'inize göre değiştirin, ben 13 yazdım)
    private final SparkMax rollerMotor;
    
    // Güvenli test hızı (%30 güç)
    private final double TEST_SPEED = 0.5; 

    public RollerCommand() {
        // Motoru tanımla
        rollerMotor = new SparkMax(20, MotorType.kBrushless);
        
        // REVLib 2026 gereği hataları temizle
        rollerMotor.clearFaults();
        
        // Varsayılan, tertemiz bir konfigürasyon oluştur ve motora uygula
        SparkMaxConfig config = new SparkMaxConfig();
        rollerMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    // --- TEMEL METOTLAR ---
    public void runRoller() {
        rollerMotor.set(TEST_SPEED);
    }

    public void stopRoller() {
        rollerMotor.set(0.0);
    }

    // --- BUTONA ATANACAK KOMUT ---
    public Command runRollerCommand() {
        return this.runEnd(
            () -> runRoller(),  // Butona basıldığında çalışır
            () -> stopRoller()  // Buton bırakıldığında durur
        );
    }

    @Override
    public void periodic() {
        // Test aşamasında burası boş kalabilir
    }
}