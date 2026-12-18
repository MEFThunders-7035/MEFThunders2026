package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class KrakenTestSubsystem extends SubsystemBase {

    // Test edilecek Kraken motoru (Kendi CAN ID'nize göre değiştirin, ben 14 yazdım)
    private final TalonFX testKraken;
    
    // Güvenli test hızı (%10 güç). Kraken çok güçlü olduğu için ilk etapta düşük tutuyoruz.
    private final double TEST_SPEED = 0.3; 

    public KrakenTestSubsystem() {
        // Motoru tanımla
        testKraken = new TalonFX(99);
        
        // Tertemiz bir konfigürasyon oluştur ve motora uygula (Fabrika ayarlarına döndürür gibi)
        TalonFXConfiguration config = new TalonFXConfiguration();
        testKraken.getConfigurator().apply(config);
    }

    // --- TEMEL METOTLAR ---
    public void runMotor() {
        testKraken.set(TEST_SPEED);
    }

    public void stopMotor() {
        testKraken.set(0.0);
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