package frc.robot.subsystems;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LEDSubsystem extends SubsystemBase {
  // RoboRIO PWM Portu (Kabloyu taktığınız yer)
  private static final int PWM_PORT = 9;

  // LED Şeridindeki toplam LED sayısı (Bunu sayıp doğru girin!)
  private static final int LED_LENGTH = 300;

  private final AddressableLED m_led;
  private final AddressableLEDBuffer m_ledBuffer;

  public LEDSubsystem() {
    // 1. Portu Tanımla
    m_led = new AddressableLED(PWM_PORT);

    // 2. Buffer (Veri tutucu) oluştur
    m_ledBuffer = new AddressableLEDBuffer(LED_LENGTH);
    m_led.setLength(m_ledBuffer.getLength());

    // 3. Veriyi gönder ve başlat
    m_led.setData(m_ledBuffer);
    m_led.start();
  }

  /**
   * Scanner (Kara Şimşek / Bounce) Efekti
   * LED bloğu yukarı gider, tepeye değince aşağı döner.
   *
   * @param r   Kırmızı (0-255)
   * @param g   Yeşil (0-255)
   * @param b   Mavi (0-255)
   * @param speed Hız (Örn: 30.0 - Sayı ne kadar büyükse o kadar hızlı)
   */

  // Gökkuşağı kaydırma değeri
  private int m_rainbowFirstPixelHue = 0;

  // Gökkuşağı efektini Command olarak döndüren metod
  public Command rainbowEffect() {
    return this.run(() -> {
      for (var i = 0; i < m_ledBuffer.getLength(); i++) {
        final var hue = (m_rainbowFirstPixelHue + (i * 180 / m_ledBuffer.getLength())) % 180;
        m_ledBuffer.setHSV(i, hue, 255, 128); // 255 tam doygunluk, 128 yarı parlaklık
      }
      m_rainbowFirstPixelHue += 3; // Hızı değiştirmek için bu sayıyı artırıp azaltabilirsiniz
      m_rainbowFirstPixelHue %= 180;
      m_led.setData(m_ledBuffer);
    }).withName("Rainbow Effect");
  } 

  public Command bounceEffect(int r, int g, int b, double speed) {
    return run(() -> {
      double time = Timer.getFPGATimestamp();
      
      // Matematiksel Formül: Üçgen Dalga (Triangle Wave)
      // Bu formül 0'dan LED_LENGTH'e çıkar, sonra 0'a geri iner.
      // Math.abs sayesinde "sektirme" (bounce) hareketi oluşur.
      double positionDouble = (time * speed) % (2 * LED_LENGTH);
      int currentPixel = (int) (LED_LENGTH - Math.abs(positionDouble - LED_LENGTH));
      
      // Sınır koruması (IndexOutOfBounds hatası almamak için)
      if (currentPixel >= LED_LENGTH) currentPixel = LED_LENGTH - 1;
      if (currentPixel < 0) currentPixel = 0;

      // 1. Önce tüm LED'leri temizle (Siyah yap)
      for (var i = 0; i < m_ledBuffer.getLength(); i++) {
        m_ledBuffer.setRGB(i, 0, 0, 0);
      }

      // 2. Hareket eden LED'i ve etrafını yak (3 LED genişliğinde bir göz)
      for (int i = -1; i <= 1; i++) {
         int p = currentPixel + i;
         if (p >= 0 && p < LED_LENGTH) {
             // Merkez parlak, yanlar biraz sönük olsun
             int dimFactor = (i == 0) ? 1 : 3; 
             m_ledBuffer.setRGB(p, r / dimFactor, g / dimFactor, b / dimFactor);
         }
      }

      // 3. Veriyi LED şeridine gönder
      m_led.setData(m_ledBuffer);
    }).ignoringDisable(true).withName("LED_Bounce");
  }
}