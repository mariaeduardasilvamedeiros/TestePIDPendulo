package frc.robot.commands.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.swerve.Swerve;

/**
 * Anda uma distância para a frente do robô (medida pela odometria) com PID + perfil
 * trapezoidal (sem arrancada). Só roda enquanto o botão está segurado: soltar = para.
 * Os ganhos aparecem em Teste/PID Distancia para ajustar ao vivo.
 */
public class AndarDistanciaCommand extends Command {

    private static final double VEL_MAX_MPS = 1.5;
    private static final double ACEL_MAX_MPS2 = 2.0;
    private static final double TOLERANCIA_M = 0.02;
    private static final double TOLERANCIA_VEL_MPS = 0.05;
    private static final double RE_MAX_M = 0.15;   // andou mais que isto para trás: para
    private static final double TEMPO_MAX_S = 8.0;

    // Compartilhado entre os comandos de 1 m e 2 m (nunca rodam juntos: ambos exigem o swerve).
    private static final ProfiledPIDController pid = new ProfiledPIDController(2.0, 0.0, 0.0,
        new TrapezoidProfile.Constraints(VEL_MAX_MPS, ACEL_MAX_MPS2));

    static {
        pid.setTolerance(TOLERANCIA_M, TOLERANCIA_VEL_MPS);
        SmartDashboard.putData("Teste/PID Distancia", pid);
    }

    private final Swerve swerve;
    private final double alvoM;
    private final Timer timer = new Timer();
    private Pose2d inicio = Pose2d.kZero;
    private double frente;
    private double lado;
    private double giroGraus;
    private boolean sentidoErrado;

    public AndarDistanciaCommand(Swerve swerve, double alvoMetros) {
        this.swerve = swerve;
        this.alvoM = alvoMetros;
        addRequirements(swerve);
        setName("Swerve - andar " + alvoMetros + " m");
    }

    @Override
    public void initialize() {
        inicio = swerve.getPose();
        frente = 0.0;
        lado = 0.0;
        giroGraus = 0.0;
        sentidoErrado = false;
        pid.reset(0.0, swerve.getRobotRelativeSpeeds().vxMetersPerSecond);
        pid.setGoal(alvoM);
        timer.restart();
    }

    @Override
    public void execute() {
        // Pose em relação ao ponto de partida: X = frente do robô na partida, Y = esquerda.
        var delta = swerve.getPose().relativeTo(inicio);
        frente = delta.getX();
        lado = delta.getY();
        giroGraus = delta.getRotation().getDegrees();

        // 🛑 Se o robô andar para o lado errado, o PID só aceleraria mais: para.
        if (frente < -RE_MAX_M) {
            sentidoErrado = true;
            return;
        }
        double vx = pid.calculate(frente, alvoM) + pid.getSetpoint().velocity;
        vx = MathUtil.clamp(vx, -VEL_MAX_MPS, VEL_MAX_MPS);
        swerve.runVelocity(new ChassisSpeeds(vx, 0.0, 0.0));
    }

    @Override
    public boolean isFinished() {
        return sentidoErrado || pid.atGoal() || timer.hasElapsed(TEMPO_MAX_S);
    }

    @Override
    public void end(boolean interrompido) {
        swerve.runVelocity(new ChassisSpeeds());
        String motivo = sentidoErrado ? "SENTIDO_ERRADO" : interrompido ? "SOLTOU" : pid.atGoal() ? "OK" : "TEMPO";
        TesteBaseLog.registrar("DIST", alvoM, frente, lado, giroGraus, timer.get(), motivo);
    }
}