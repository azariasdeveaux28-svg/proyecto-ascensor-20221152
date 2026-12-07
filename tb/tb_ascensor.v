`timescale 1ns/1ps
// Testbench del ascensor (etapa 8). Reloj "lento": CLK_HZ=10000 -> 10 ciclos por ms.
// Parpadeo lento = 1 Hz -> medio periodo de 5000 ciclos; rapido = 1250 ciclos.
module tb_ascensor;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg  [2:0] btn_piso  = 3'b111;
    reg        btn_paro  = 1'b1;
    reg        btn_reset = 1'b1;
    wire [2:0] fc;
    wire       in1, in2, en, led_paro, led_fallo;
    wire [2:0] leds;
    wire [6:0] seg;

    localparam S_INIT = 0, S_HOMING = 1, S_IDLE = 2, S_SUBE = 3,
               S_BAJA = 4, S_PARADA = 5, S_FALLO = 6;

    // Codigos del display (activo en alto)
    localparam [6:0] D_1 = 7'b0110000, D_2 = 7'b1101101, D_3 = 7'b1111001,
                     D_E = 7'b1001111, D_G = 7'b0000001;

    ascensor_top #(
        .CLK_HZ(10000), .DEBOUNCE_MS(5), .FC_DEBOUNCE_MS(5),
        .DWELL_MS(20), .DEAD_MS(5), .MOVE_TIMEOUT_MS(150)
    ) dut (
        .clk(clk), .btn_piso(btn_piso), .btn_paro(btn_paro), .btn_reset(btn_reset),
        .fin_carrera(fc),
        .motor_in1(in1), .motor_in2(in2), .motor_en(en),
        .leds_piso(leds), .led_paro(led_paro), .led_fallo(led_fallo), .seg(seg)
    );

    // Segunda instancia con display de anodo comun (SEG_ACTIVE_LOW=1). Solo se usa
    // para comprobar la polaridad de sus segmentos.
    wire [6:0] seg2;
    ascensor_top #(
        .CLK_HZ(10000), .DEBOUNCE_MS(5), .FC_DEBOUNCE_MS(5),
        .DWELL_MS(20), .DEAD_MS(5), .MOVE_TIMEOUT_MS(150), .SEG_ACTIVE_LOW(1)
    ) dut2 (
        .clk(clk), .btn_piso(btn_piso), .btn_paro(btn_paro), .btn_reset(btn_reset),
        .fin_carrera(fc),
        .motor_in1(), .motor_in2(), .motor_en(),
        .leds_piso(), .led_paro(), .led_fallo(), .seg(seg2)
    );

    // Modelo de la cabina: posicion 0..260, pisos en 30, 130 y 230
    // (ventana de +-10 alrededor de cada piso), 1 unidad cada 8 ciclos
    integer pos       = 130;
    integer div       = 0;
    reg     bloqueado = 1'b0;   // 1 = cabina atascada (el motor gira pero no avanza)
    reg     fc_extra  = 1'b0;   // 1 = fuerza el sensor del piso 1 (falla de dos sensores)

    always @(posedge clk) begin
        div = div + 1;
        if (div >= 8) begin
            div = 0;
            if (!bloqueado) begin
                if (en && in1 && !in2 && pos < 260)      pos = pos + 1;
                else if (en && in2 && !in1 && pos > 0)   pos = pos - 1;
            end
        end
    end

    assign fc = { (pos >= 220 && pos <= 240),
                  (pos >= 120 && pos <= 140),
                  (pos >= 20  && pos <= 40) } | {2'b00, fc_extra};

    // Monitores de seguridad del puente H
    integer errors = 0;
    reg [1:0] prev_motor = 2'b00;

    always @(posedge clk) begin
        if (in1 && in2) begin
            errors = errors + 1;
            $display("ERROR: IN1 e IN2 activos a la vez (t=%0t)", $time);
        end
        if ((prev_motor == 2'b10 && {in1, in2} == 2'b01) ||
            (prev_motor == 2'b01 && {in1, in2} == 2'b10)) begin
            errors = errors + 1;
            $display("ERROR: inversion de giro sin tiempo muerto (t=%0t)", $time);
        end
        prev_motor <= {in1, in2};
    end

    // Monitor de polaridad del display. Se evalua en el flanco de bajada (mitad
    // del ciclo, con todo estable) y compara cada salida contra el valor interno
    // de SU PROPIA instancia, sin cruzar una instancia con la otra:
    //   - dut  (catodo comun): seg  debe ser igual a seg_alto
    //   - dut2 (anodo comun):  seg2 debe ser el complemento de seg_alto
    reg mon = 1'b0;
    initial begin
        #2000;
        mon = 1'b1;
    end

    always @(negedge clk) begin
        if (mon && seg !== dut.seg_alto) begin
            errors = errors + 1;
            $display("ERROR: seg no coincide con seg_alto (t=%0t)", $time);
        end
        if (mon && seg2 !== ~dut2.seg_alto) begin
            errors = errors + 1;
            $display("ERROR: seg2 no es el complemento de seg_alto (t=%0t)", $time);
        end
    end

    // Utilidades
    integer n;

    task esperar(input integer k);
        begin
            repeat (k) @(posedge clk);
        end
    endtask

    task check(input cond, input [8*60:1] msg);
        begin
            if (cond) $display("  ok   : %0s", msg);
            else begin
                errors = errors + 1;
                $display("  FALLA: %0s (t=%0t)", msg, $time);
            end
        end
    endtask

    task esperar_estado(input integer est, input integer max_ciclos);
        integer m;
        begin
            m = 0;
            while (dut.estado != est && m < max_ciclos) begin
                @(posedge clk);
                m = m + 1;
            end
            if (dut.estado != est) begin
                errors = errors + 1;
                $display("  FALLA: no llego al estado %0d (estado=%0d, t=%0t)",
                         est, dut.estado, $time);
            end
        end
    endtask

    task esperar_parada_en(input integer p, input integer max_ciclos);
        integer m;
        begin
            m = 0;
            while (!(dut.estado == S_PARADA && dut.ultimo_piso == p) && m < max_ciclos) begin
                @(posedge clk);
                m = m + 1;
            end
            if (!(dut.estado == S_PARADA && dut.ultimo_piso == p)) begin
                errors = errors + 1;
                $display("  FALLA: no se detuvo en el piso %0d (estado=%0d, piso=%0d, t=%0t)",
                         p, dut.estado, dut.ultimo_piso, $time);
            end
        end
    endtask

    task pulsar_piso(input integer k);
        begin
            btn_piso[k] = 1'b0; esperar(80);
            btn_piso[k] = 1'b1; esperar(80);
        end
    endtask

    task pulsar_paro;
        begin
            btn_paro = 1'b0; esperar(80);
            btn_paro = 1'b1; esperar(80);
        end
    endtask

    task pulsar_reset;
        begin
            btn_reset = 1'b0; esperar(80);
            btn_reset = 1'b1; esperar(80);
        end
    endtask

    // Secuencia de pruebas
    integer p0;

    initial begin
        $dumpfile("tb_ascensor.vcd");
        $dumpvars(0, tb_ascensor);

        $display("== 1) Arranque con la cabina en el piso 2");
        esperar(10);
        check(seg == D_G, "piso aun desconocido: display muestra '-'");
        esperar(390);
        check(dut.estado == S_IDLE && dut.ultimo_piso == 2, "arranca en reposo, piso 2");
        check(seg == D_2, "display muestra 2");
        check(leds == 3'b010, "LED del piso 2 encendido");
        check(!en && !in1 && !in2, "motor apagado");
        check(!led_paro && !led_fallo, "LEDs de paro y fallo apagados");

        $display("== 2) Paro con la cabina en movimiento y peticion guardada");
        pulsar_piso(2);
        esperar(300);
        check(dut.estado == S_SUBE, "subiendo antes del paro");
        check(pos > 140 && pos < 220, "la cabina esta entre el piso 2 y el 3");
        pulsar_paro;
        check(!en && !in1 && !in2, "motor apagado en paro");
        p0 = pos;
        pulsar_piso(0);
        esperar(300);
        check(pos == p0, "la cabina no se mueve en paro");
        check(dut.estado == S_SUBE, "el estado se conserva durante el paro");
        check(dut.pending[0] == 1'b1, "la peticion del piso 1 se guarda en paro");
        n = 0;
        while (!led_paro && n < 12000) begin
            @(posedge clk);
            n = n + 1;
        end
        check(led_paro, "led_paro parpadea mientras esta en paro");
        check(!led_fallo, "led_fallo apagado en paro");
        pulsar_paro;
        check(!led_paro, "led_paro se apaga al reanudar");
        esperar_parada_en(3, 4000);
        check(pos >= 220 && pos <= 240, "tras reanudar llega al piso 3");
        check(seg == D_3 && leds == 3'b100, "display y LED muestran el piso 3");
        esperar_parada_en(1, 4000);
        check(pos >= 20 && pos <= 40, "y despues atiende la peticion guardada (piso 1)");
        check(seg == D_1 && leds == 3'b001, "display y LED muestran el piso 1");
        esperar_estado(S_IDLE, 1000);

        $display("== 3) Paro en reposo: guarda la peticion y la atiende al reanudar");
        pulsar_paro;
        pulsar_piso(1);
        esperar(300);
        check(dut.estado == S_IDLE && !en && !in1 && !in2, "en paro no se mueve");
        check(dut.pending[1] == 1'b1, "la peticion del piso 2 queda guardada");
        pulsar_paro;
        esperar_parada_en(2, 3000);
        check(pos >= 120 && pos <= 140, "al reanudar atiende la peticion (piso 2)");
        check(seg == D_2, "display muestra 2");
        esperar_estado(S_IDLE, 1000);

        $display("== 4) Fallo por timeout (cabina atascada) y recuperacion con reset");
        bloqueado = 1'b1;
        pulsar_piso(2);
        esperar_estado(S_FALLO, 4000);
        esperar(3);
        check(!en && !in1 && !in2, "motor apagado en FALLO");
        check(seg == D_E, "display muestra E en fallo");
        n = 0;
        while (!led_fallo && n < 3000) begin
            @(posedge clk);
            n = n + 1;
        end
        check(led_fallo, "led_fallo parpadea en fallo");
        check(!led_paro, "led_paro apagado en fallo");
        esperar(500);
        pulsar_piso(0);
        esperar(300);
        check(dut.estado == S_FALLO && !en && !in1 && !in2, "en FALLO ignora los botones");
        bloqueado = 1'b0;
        pulsar_reset;
        esperar(600);
        check(dut.estado == S_IDLE && dut.ultimo_piso == 2, "el reset recupera el sistema en el piso 2");
        check(dut.pending == 3'b000, "el reset borra las peticiones");
        check(seg == D_2 && !led_fallo, "display vuelve a 2 y led_fallo se apaga");

        $display("== 5) Fallo por dos finales de carrera activos");
        fc_extra = 1'b1;
        esperar(200);
        check(dut.estado == S_FALLO, "dos sensores a la vez: FALLO");
        check(seg == D_E, "display muestra E");
        esperar(3);
        check(!en && !in1 && !in2, "motor apagado");
        fc_extra = 1'b0;
        pulsar_reset;
        esperar(600);
        check(dut.estado == S_IDLE && dut.ultimo_piso == 2, "el reset recupera el sistema");

        $display("== 6) Timeout en el homing (sin encontrar piso)");
        bloqueado = 1'b1;
        pos = 180;
        pulsar_reset;
        check(seg == D_G, "entre pisos tras reset: display muestra '-'");
        esperar_estado(S_FALLO, 4000);
        esperar(3);
        check(!en && !in1 && !in2, "motor apagado tras el timeout del homing");
        check(seg == D_E, "display muestra E");
        bloqueado = 1'b0;
        pulsar_reset;
        esperar_parada_en(2, 4000);
        check(pos >= 120 && pos <= 140, "tras reset el homing encuentra el piso 2");
        check(seg == D_2, "display muestra 2");
        esperar_estado(S_IDLE, 1000);

        if (errors == 0) $display("\n*** ASCENSOR (etapa 8): TODAS LAS PRUEBAS PASARON ***");
        else             $display("\n*** ASCENSOR (etapa 8): %0d ERRORES ***", errors);
        $finish;
    end

    // Seguridad: corta la simulacion si algo se cuelga
    initial begin
        #40_000_000;
        $display("TIMEOUT GLOBAL");
        $finish;
    end

endmodule
