package frc.robot.subsystems;

// CTRE Phoenix kütüphanesinden Victor SPX'i import ediyoruz
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ElevatorSubsystem extends SubsystemBase {
    
    // Artık VictorSP değil, WPI_VictorSPX kullanıyoruz
    private final WPI_VictorSPX elevatorMotor;

    public ElevatorSubsystem() {
        // Bunlar artık RoboRIO'daki PWM portları değil, CAN hattındaki ID numaraları!
        elevatorMotor = new WPI_VictorSPX(123);

        // Fabrika ayarlarına sıfırlama (Güvenlik için çok önemlidir)
        elevatorMotor.configFactoryDefault();

        // İki motor karşılıklıysa birbirleriyle inatlaşmasınlar diye birini TERS çeviriyoruz.
        // Mekaniğe göre hangisinin ters dönmesi gerektiğine deneyerek karar verin.
        elevatorMotor.setInverted(true); 
    }

    /**
     * İki motoru aynı anda %50 (0.5) güçte çalıştırır. (İçeri Alma)
     */
    public void runElevator() {
        elevatorMotor.set(1);
    }

    /**
     * İki motoru aynı anda ters yönde %50 (-0.5) güçte çalıştırır. (Dışarı Kusma)
     */
    public void reverseElevator() {
        elevatorMotor.set(-1);
    }

    /**
     * İki motoru aynı anda durdurur.
     */
    public void stopElevator() {
        elevatorMotor.set(0.0);
    }

    // --- BUTTON BINDING İÇİN HAZIR KOMUTLAR ---
    
    public Command runElevatorCommand() {
        return this.runEnd(
            () -> this.runElevator(), 
            () -> this.stopElevator()
        );
    }

    public Command reverseElevatorCommand() {
        return this.runEnd(
            () -> this.reverseElevator(), 
            () -> this.stopElevator()
        );
    }
}