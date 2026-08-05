package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Mecanum TeleOp + Odometria", group = "TeleOp")
public class codeTest extends LinearOpMode {

    // ---- Motores do drivetrain ----
    private DcMotor frontLeft, frontRight, backLeft, backRight;

    // ---- Encoders do kit de odometria (dead wheels) ----
    private DcMotor odoLeft, odoRight, odoStrafe;

    // ---- Constantes de odometria (AJUSTAR conforme o hardware) ----
    static final double TICKS_PER_REV     = 8192;  // ex.: goBILDA Odometry Pod (2000 CPR x4)
    static final double WHEEL_DIAMETER_MM = 35.0;   // diametro da roda de odometria
    static final double MM_PER_TICK       = (Math.PI * WHEEL_DIAMETER_MM) / TICKS_PER_REV;
    static final double TRACK_WIDTH_MM    = 300.0;  // distancia entre as rodas de odometria esq/dir
    static final double FORWARD_OFFSET_MM = 100.0;  // distancia da roda lateral ao centro de rotacao

    // ---- Pose estimada do robo (mm, mm, radianos) ----
    private double robotX = 0, robotY = 0, robotHeading = 0;
    private int lastLeft = 0, lastRight = 0, lastStrafe = 0;

    // ---- Estados de controle ----
    private boolean fieldCentric = false;
    private boolean slowMode = false;
    private boolean lastY = false, lastRightBumper = false;

    @Override
    public void runOpMode() {

        // === Inicializacao do hardware ===
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        // Padrao mecanum: um lado invertido para "power positivo" andar pra frente nos dois lados
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        odoLeft   = hardwareMap.get(DcMotor.class, "odoLeft");
        odoRight  = hardwareMap.get(DcMotor.class, "odoRight");
        odoStrafe = hardwareMap.get(DcMotor.class, "odoStrafe");

        odoLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        odoRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        odoStrafe.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        odoLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        odoRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        odoStrafe.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Robo pronto. Toque em START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            atualizarOdometria();
            lerControlesEAcionarMotores();
            atualizarTelemetria();
        }
    }

    /** Le os joysticks, aplica field-centric/modo lento se ativados, e envia potencia aos motores. */
    private void lerControlesEAcionarMotores() {

        // Botao Y alterna robo-centrico / campo-centrico (deteccao de borda de subida)
        boolean y = gamepad1.y;
        if (y && !lastY) fieldCentric = !fieldCentric;
        lastY = y;

        // Bumper direito alterna modo lento (precisao)
        boolean rb = gamepad1.right_bumper;
        if (rb && !lastRightBumper) slowMode = !slowMode;
        lastRightBumper = rb;

        // Botao B zera a pose (origem/heading) da odometria
        if (gamepad1.b) {
            robotX = 0;
            robotY = 0;
            robotHeading = 0;
        }

        double y1 = -gamepad1.left_stick_y;   // frente/tras
        double x1 =  gamepad1.left_stick_x;   // strafe
        double rx =  gamepad1.right_stick_x;  // rotacao

        if (fieldCentric) {
            double heading = robotHeading;
            double rotX = x1 * Math.cos(-heading) - y1 * Math.sin(-heading);
            double rotY = x1 * Math.sin(-heading) + y1 * Math.cos(-heading);
            x1 = rotX;
            y1 = rotY;
        }

        double denominator = Math.max(Math.abs(y1) + Math.abs(x1) + Math.abs(rx), 1);
        double flPower = (y1 + x1 + rx) / denominator;
        double blPower = (y1 - x1 + rx) / denominator;
        double frPower = (y1 - x1 - rx) / denominator;
        double brPower = (y1 + x1 - rx) / denominator;

        double fator = slowMode ? 0.35 : 1.0;

        frontLeft.setPower(flPower * fator);
        backLeft.setPower(blPower * fator);
        frontRight.setPower(frPower * fator);
        backRight.setPower(brPower * fator);
    }

    /** Atualiza a pose (x, y, heading) do robo a partir dos encoders de odometria. */
    private void atualizarOdometria() {
        int currentLeft   = odoLeft.getCurrentPosition();
        int currentRight  = odoRight.getCurrentPosition();
        int currentStrafe = odoStrafe.getCurrentPosition();

        int deltaLeftTicks   = currentLeft   - lastLeft;
        int deltaRightTicks  = currentRight  - lastRight;
        int deltaStrafeTicks = currentStrafe - lastStrafe;

        lastLeft   = currentLeft;
        lastRight  = currentRight;
        lastStrafe = currentStrafe;

        double dLeft   = deltaLeftTicks   * MM_PER_TICK;
        double dRight  = deltaRightTicks  * MM_PER_TICK;
        double dStrafe = deltaStrafeTicks * MM_PER_TICK;

        double dTheta   = (dRight - dLeft) / TRACK_WIDTH_MM;
        double dForward = (dLeft + dRight) / 2.0;
        double dLateral = dStrafe - FORWARD_OFFSET_MM * dTheta;

        // Usa o heading medio do intervalo para melhorar a precisao em curvas
        double avgHeading = robotHeading + dTheta / 2.0;

        robotX += dForward * Math.cos(avgHeading) - dLateral * Math.sin(avgHeading);
        robotY += dForward * Math.sin(avgHeading) + dLateral * Math.cos(avgHeading);
        robotHeading += dTheta;

        // Mantem heading normalizado entre -PI e PI
        robotHeading = Math.atan2(Math.sin(robotHeading), Math.cos(robotHeading));
    }

    private void atualizarTelemetria() {
        telemetry.addData("Modo", fieldCentric ? "Campo-centrico" : "Robo-centrico");
        telemetry.addData("Velocidade", slowMode ? "Lenta (35%)" : "Normal (100%)");
        telemetry.addData("X (mm)", "%.1f", robotX);
        telemetry.addData("Y (mm)", "%.1f", robotY);
        telemetry.addData("Heading (graus)", "%.1f", Math.toDegrees(robotHeading));
        telemetry.update();
    }
}