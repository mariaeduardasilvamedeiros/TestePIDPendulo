package frc.robot.commands.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.swerve.Swerve;

/**
 * Gira o robô no lugar (anti-horário positivo) pelo ângulo pedido, somando a variação do
 * giroscópio (funciona acima de 180°). Só roda enquanto o botão está segurado.
 * Os ganhos aparecem em Teste/PID Giro.
 */
public class GirarAnguloCommand extends Command {

    private static final double OMEGA_MAX_RAD_S = 3.0;
    private static final double ACEL_MAX_RAD_S2 = 6.0;
    private static final double TOLERANCIA_RAD = Math.toRadians(2.0);
    private static final double TOLERANCIA_VEL_RAD_S = 0.1;
    private static final double RE_MAX_RAD = Math.toRadians(20.0);
    private static final double TEMPO_MAX_S = 8.0;

    private static final ProfiledPIDController pid = new ProfiledPIDController(4.0, 0.0, 0.0,
        new TrapezoidProfile.Constraints(OMEGA_MAX_RAD_S, ACEL_MAX_RAD_S2));

    static {
        pid.setTolerance(TOLERANCIA_RAD, TOLERANCIA_VEL_RAD_S);
        SmartDashboard.putData("Teste/PID Giro", pid);
    }

    private final Swerve swerve;
    private final double alvoRad;
    private final Timer timer = new Timer();
    private Translation2d inicio = Translation2d.kZero;
    private double ultimoRad;
    private double acumuladoRad;
    private double derivaM;
    private boolean sentidoErrado;

    public GirarAnguloCommand(Swerve swerve, double alvoGraus) {
        this.swerve = swerve;
        this.alvoRad = Math.toRadians(alvoGraus);
        addRequirements(swerve);
        setName("Swerve - girar " + alvoGraus + "°");
    }

    @Override
    public void initialize() {
        inicio = swerve.getPose().getTranslation();
        ultimoRad = swerve.getHeading().getRadians();
        acumuladoRad = 0.0;
        derivaM = 0.0;
        sentidoErrado = false;
        pid.reset(0.0, swerve.getRobotRelativeSpeeds().omegaRadiansPerSecond);
        pid.setGoal(alvoRad);
        timer.restart();
    }

    @Override
    public void execute() {
        double atual = swerve.getHeading().getRadians();
        acumuladoRad += MathUtil.angleModulus(atual - ultimoRad);
        ultimoRad = atual;
        derivaM = swerve.getPose().getTranslation().getDistance(inicio);

        // 🛑 Girou para o lado errado: o PID só aceleraria mais.
        if (acumuladoRad < -RE_MAX_RAD) {
            sentidoErrado = true;
            return;
        }
        double omega = pid.calculate(acumuladoRad, alvoRad) + pid.getSetpoint().velocity;
        omega = MathUtil.clamp(omega, -OMEGA_MAX_RAD_S, OMEGA_MAX_RAD_S);
        swerve.runVelocity(new ChassisSpeeds(0.0, 0.0, omega));
    }

    @Override
    public boolean isFinished() {
        return sentidoErrado || pid.atGoal() || timer.hasElapsed(TEMPO_MAX_S);
    }

    @Override
    public void end(boolean interrompido) {
        swerve.runVelocity(new ChassisSpeeds());
        String motivo = sentidoErrado ? "SENTIDO_ERRADO" : interrompido ? "SOLTOU" : pid.atGoal() ? "OK" : "TEMPO";
        TesteBaseLog.registrar("GIRO", Math.toDegrees(alvoRad), Math.toDegrees(acumuladoRad),
            derivaM, 0.0, timer.get(), motivo);
    }
}