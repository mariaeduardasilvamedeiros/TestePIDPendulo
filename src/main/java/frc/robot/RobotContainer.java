package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.elevatorpivot.ElevatorPivotConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.ElevatorPivotCommands;
import frc.robot.commands.manipulador.ManipuladorAbrirCommand;
import frc.robot.commands.manipulador.ManipuladorFecharCommand;
import frc.robot.commands.manipulador.ManipuladorGirarManualCommand;
import frc.robot.commands.manipulador.ManipuladorTesteCommand;
import frc.robot.commands.swerve.AndarDistanciaCommand;
import frc.robot.commands.swerve.GirarAnguloCommand;
import frc.robot.commands.swerve.SwerveDirigirCommand;
import frc.robot.subsystems.elevatorpivot.ElevatorPivot;
import frc.robot.subsystems.manipulador.Manipulador;
import frc.robot.subsystems.manipulador.ManipuladorConstants;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveConstants;

public class RobotContainer {
  // 🧪 Teste da base (RT = 1 m, RB = 2 m, LT = 360°). Colocar false na competição:
  // um toque sem querer no gatilho faria o robô andar ou girar.
  private static final boolean kTesteBaseHabilitado = true;

  // #region 🔌 Subsistemas e controle
  private final ElevatorPivot m_elevatorPivot;
  private final CommandXboxController m_driverController;
  private Manipulador m_manipulador;
  private Swerve m_swerve;
  // #endregion

  // #region ⚙️ Inicialização e comando padrão
  public RobotContainer() {
    this(new ElevatorPivot(),
        new CommandXboxController(OperatorConstants.kDriverControllerPort));
    // 🛑 Uma falha ao criar o manipulador (ex.: motor recusando a configuração)
    // não pode derrubar o programa inteiro: o pivô continua funcionando.
    try {
      configureManipulador(new Manipulador());
    } catch (RuntimeException e) {
      m_manipulador = null;
      DriverStation.reportError("Manipulador desligado: falha ao iniciar (" + e + ")",
          e.getStackTrace());
    }
    // 🛑 O mesmo para o swerve: uma falha nele não derruba o pivô nem o manipulador.
    try {
      configureSwerve(new Swerve());
    } catch (RuntimeException e) {
      m_swerve = null;
      DriverStation.reportError("Swerve desligado: falha ao iniciar (" + e + ")",
          e.getStackTrace());
    }
  }

  public RobotContainer(ElevatorPivot pivot, CommandXboxController controller) {
    m_elevatorPivot = pivot;
    m_driverController = controller;
    m_elevatorPivot.setDefaultCommand(ElevatorPivotCommands.segurar(m_elevatorPivot));
    configureBindings();
  }
  // #endregion

  // #region 🎮 Xbox — RB abre, RT fecha, A/B/X posições, Y para, START zera
  private void configureBindings() {
    // ⚠️ 19/11/2026: com o pivô desligado (ElevatorPivotConstants.kEnabled = false) estes
    // botões não fazem nada no pivô, e Y, A e START passaram a ser do swerve
    // (configureSwerve). Antes de ligar o pivô de novo, trocar os botões de um dos dois.
    var controlEnabled = new Trigger(m_elevatorPivot::isControlModeEnabled);
    var close = m_driverController.rightTrigger(OperatorConstants.kRightTriggerThreshold);
    var open = m_driverController.rightBumper();
    var stop = m_driverController.y();

    // Xbox: RB (R1) abre; RT (R2) fecha. Ambos juntos mantem posicao.
    // Y tem prioridade e aplica neutro.
    close.and(open.negate()).and(stop.negate()).and(controlEnabled)
        .whileTrue(ElevatorPivotCommands.subir(m_elevatorPivot));
    open.and(close.negate()).and(stop.negate()).and(controlEnabled)
        .whileTrue(ElevatorPivotCommands.descer(m_elevatorPivot));
    stop.and(controlEnabled).whileTrue(ElevatorPivotCommands.parar(m_elevatorPivot));

    // A, B e X: posicoes fixas a partir do zero. Um toque basta: o pivo vai ate
    // a posicao e continua segurando ate RB/RT, Y ou outra posicao assumir.
    bindPosition(m_driverController.a(), ElevatorPivotConstants.kPositionADeg, "PosicaoA",
        stop, controlEnabled);
    bindPosition(m_driverController.b(), ElevatorPivotConstants.kPositionBDeg, "PosicaoB",
        stop, controlEnabled);
    bindPosition(m_driverController.x(), ElevatorPivotConstants.kPositionXDeg, "PosicaoX",
        stop, controlEnabled);

    // START somente desabilitado, com o braco na marca fisica de zero.
    // A verificacao de Disabled fica no subsistema: manter START pressionado
    // durante uma troca de modo nao deve criar um novo evento de zero.
    m_driverController.start().onTrue(ElevatorPivotCommands.zerar(m_elevatorPivot));
  }

  private void bindPosition(
      Trigger button, double openDeg, String name, Trigger stop, Trigger controlEnabled) {
    button.and(stop.negate()).and(controlEnabled)
        .onTrue(ElevatorPivotCommands.irPara(m_elevatorPivot, openDeg, name));
  }
  // #endregion

  // #region 🎮 Manipulador real ou simulado — direcional do Xbox
  private void configureManipulador(Manipulador manipulador) {
    m_manipulador = manipulador;
    var enabled = new Trigger(DriverStation::isTeleopEnabled)
        .and(m_driverController.back().negate()).and(m_driverController.start().negate());
    m_driverController.povLeft().and(enabled).whileTrue(new ManipuladorAbrirCommand(manipulador));
    m_driverController.povRight().and(enabled).whileTrue(new ManipuladorFecharCommand(manipulador));
    // Direcional: posicao com MAXMotion; soltar freia e mantem a posicao.
    m_driverController.povUp().and(enabled).whileTrue(new ManipuladorGirarManualCommand(manipulador, +1));
    m_driverController.povDown().and(enabled).whileTrue(new ManipuladorGirarManualCommand(manipulador, -1));
    // Garra: zero automatico ao iniciar aberta, conforme montagem da equipe.
    // BACK desabilitado: zero do giro; tambem permite refazer o zero da garra aberta.
    // ⚠️ 23/11/2026: BACK passou a ser também a velocidade reduzida do swerve
    // (configureSwerve). Com os motores do manipulador desligados (ManipuladorConstants)
    // estes dois não fazem nada; antes de ligar o manipulador, trocar o botão de um dos dois.
    m_driverController.back().onTrue(Commands.runOnce(manipulador::zeroHere, manipulador)
        .ignoringDisable(true));
    m_driverController.back().and(new Trigger(DriverStation::isEnabled))
        .whileTrue(Commands.run(manipulador::stopAll, manipulador));
    SmartDashboard.putData("Manipulador/Zerar", Commands.runOnce(manipulador::zeroHere, manipulador)
        .ignoringDisable(true));
    SmartDashboard.putData("Manipulador/TesteCompleto", new ManipuladorTesteCommand(manipulador));
  }
  // #endregion

  // #region 🛞 Swerve — analógicos, LT lento, Y campo/robô, A ou LB freio, START rodas em 0°, BACK velocidade reduzida, L3 zera a frente
  private void configureSwerve(Swerve swerve) {
    m_swerve = swerve;
    // Analógico esquerdo anda (orientado ao campo ou ao robô) e o direito gira.
    // Os eixos do Xbox são positivos para baixo e para a direita.
    swerve.setDefaultCommand(new SwerveDirigirCommand(swerve,
        () -> -m_driverController.getLeftY(),
        () -> -m_driverController.getLeftX(),
        () -> -m_driverController.getRightX(),
        m_driverController.leftTrigger(OperatorConstants.kLeftTriggerThreshold)));

    // Y: alterna pilotagem orientada ao CAMPO (começa assim) ↔ orientada ao ROBÔ.
    // Não interrompe a pilotagem; o modo aparece em Swerve/Pilotagem e na Driver Station.
    m_driverController.y().onTrue(Commands.runOnce(swerve::toggleFieldCentric)
        .ignoringDisable(true).withName("Swerve - campo/robô"));

    // A (ou LB) segurado: freio, rodas em X, o robô resiste a ser empurrado.
    // Soltar volta a dirigir.
    m_driverController.a().or(m_driverController.leftBumper()).and(DriverStation::isTeleopEnabled)
        .whileTrue(Commands.run(swerve::setX, swerve).withName("Swerve - freio (X)"));

    // START: as 4 rodas param e apontam para a frente (0°), sem inverter nenhuma 180°.
    // Ficam assim até mexer um analógico (aí volta a dirigir).
    m_driverController.start().and(DriverStation::isTeleopEnabled)
        .onTrue(Commands.run(swerve::alignWheelsStraight, swerve)
            .until(() -> !DriverStation.isTeleopEnabled() || driverSticksMoved())
            .withName("Swerve - rodas em 0°"));
    if (ElevatorPivotConstants.kEnabled) {
      DriverStation.reportWarning("Y, A e START estão no swerve E no pivô (RobotContainer):"
          + " trocar os botões de um dos dois antes de usar o pivô.", false);
    }
    // BACK (botão ao lado do START), um toque: liga/desliga a velocidade reduzida (30% a
    // menos no andar e no giro). Vale desabilitado também; aparece em Swerve/Velocidade.
    m_driverController.back().onTrue(Commands.runOnce(swerve::toggleReducedSpeed)
        .ignoringDisable(true).withName("Swerve - velocidade reduzida"));
    if (ManipuladorConstants.ROTATION_MOTOR_ENABLED || ManipuladorConstants.CLAW_MOTOR_ENABLED
        || ManipuladorConstants.WHEELS_MOTOR_ENABLED) {
      DriverStation.reportWarning("BACK está no swerve (velocidade reduzida) E no manipulador (zero)"
          + " (RobotContainer): trocar o botão de um dos dois antes de usar o manipulador.", false);
    }
    // L3 (apertar o analógico esquerdo): com a frente do robô apontando para longe
    // da Driver Station, define essa direção como a frente do campo.
    m_driverController.leftStick().onTrue(Commands.runOnce(swerve::zeroHeading)
        .ignoringDisable(true).withName("Swerve - zerar frente"));
    SmartDashboard.putData("Swerve/ZerarFrente", Commands.runOnce(swerve::zeroHeading)
        .ignoringDisable(true).withName("Swerve - zerar frente"));

    if (kTesteBaseHabilitado) configureTesteBase(swerve);
  }

  /** Algum analógico do piloto fora da zona morta (para sair do alinhamento em 0°). */
  private boolean driverSticksMoved() {
    double deadband = SwerveConstants.JOYSTICK_DEADBAND;
    return Math.hypot(m_driverController.getLeftX(), m_driverController.getLeftY()) > deadband
        || Math.abs(m_driverController.getRightX()) > deadband;
  }

  /**
   * 🧪 Teste da base para medir erro e variação (resultado em Teste/Ultimo e em
   * teste_base.csv no roboRIO). Segurou = anda; soltou = para; segurou até o fim =
   * termina e registra. ⚠️ RT e RB também são do pivô (só quando ele está ligado).
   */
  private void configureTesteBase(Swerve swerve) {
    var teleop = new Trigger(DriverStation::isTeleopEnabled);
    m_driverController.rightTrigger(OperatorConstants.kRightTriggerThreshold).and(teleop)
        .whileTrue(new AndarDistanciaCommand(swerve, 1.0));
    m_driverController.rightBumper().and(teleop)
        .whileTrue(new AndarDistanciaCommand(swerve, 2.0));
    m_driverController.leftTrigger(OperatorConstants.kLeftTriggerThreshold).and(teleop)
        .whileTrue(new GirarAnguloCommand(swerve, 360.0));
    DriverStation.reportWarning("TESTE DA BASE ligado: RT = 1 m, RB = 2 m, LT = 360°"
        + " (kTesteBaseHabilitado no RobotContainer).", false);
  }

  public void stopSwerve() {
    if (m_swerve != null) m_swerve.stop();
  }
  // #endregion

  // #region 🛑 Parada do pivô
  public void stopElevatorPivot() {
    m_elevatorPivot.stop();
    if (m_manipulador != null) m_manipulador.stopAll();
  }
  // #endregion

  // #region 🤖 Comando autônomo
  public Command getAutonomousCommand() {
    return Commands.none();
  }
  // #endregion
}