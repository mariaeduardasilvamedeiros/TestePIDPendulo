package frc.robot.commands.swerve;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * Registra cada teste da base (1 m, 2 m, 360°) no painel, na Driver Station e em
 * teste_base.csv (no roboRIO: /home/lvuser/teste_base.csv; na simulação: pasta do projeto).
 */
public final class TesteBaseLog {
    private static final File ARQUIVO = new File(Filesystem.getOperatingDirectory(), "teste_base.csv");
    private static int contador = 0;

    private TesteBaseLog() {
    }

    /**
     * @param tipo     "DIST" (alvo e odometria em metros) ou "GIRO" (em graus)
     * @param lateral  DIST: desvio para o lado (m); GIRO: quanto o centro do robô andou (m)
     * @param giroExtra DIST: quanto a frente do robô girou sem querer (graus); GIRO: 0
     */
    public static void registrar(String tipo, double alvo, double odometria, double lateral,
            double giroExtra, double tempo, String motivo) {
        contador++;
        double erro = odometria - alvo;
        double bateria = RobotController.getBatteryVoltage();
        String resumo = String.format(Locale.US,
            "#%d %s alvo=%.2f odometria=%.3f erro=%+.3f lateral=%+.3f giroExtra=%+.1f t=%.2fs %.1fV [%s]",
            contador, tipo, alvo, odometria, erro, lateral, giroExtra, tempo, bateria, motivo);
        SmartDashboard.putString("Teste/Ultimo", resumo);
        DriverStation.reportWarning("Teste da base " + resumo, false);
        try {
            boolean novo = !ARQUIVO.exists();
            try (FileWriter w = new FileWriter(ARQUIVO, true)) {
                if (novo) {
                    w.write("n,tipo,alvo,odometria,erro_odom,lateral_ou_deriva_m,giro_extra_graus,tempo_s,bateria_V,motivo\n");
                }
                w.write(String.format(Locale.US, "%d,%s,%.3f,%.3f,%.3f,%.3f,%.1f,%.2f,%.2f,%s\n",
                    contador, tipo, alvo, odometria, erro, lateral, giroExtra, tempo, bateria, motivo));
            }
        } catch (IOException e) {
            DriverStation.reportWarning("Teste da base: não consegui salvar o CSV (" + e.getMessage() + ")", false);
        }
    }
}