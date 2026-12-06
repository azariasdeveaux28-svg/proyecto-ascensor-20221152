`timescale 1ns/1ps
// Testbench del ascensor (etapa 5). Reloj "lento": CLK_HZ=10000 -> 10 ciclos por ms.
module tb_ascensor;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg  [2:0] btn_piso = 3'b111;
    wire [2:0] fc;
    wire       in1, in2, en;
    wire [2:0] leds;

    localparam S_IDLE = 0, S_SUBE = 1, S_BAJA = 2, S_PARADA = 3;

    ascensor_top #(
        .CLK_HZ(10000), .DEBOUNCE_MS(5), .FC_DEBOUNCE_MS(5),
        .DWELL_MS(20), .DEAD_MS(5)
    ) dut (
        .clk(clk), .btn_piso(btn_piso), .fin_carrera(fc),
        .motor_in1(in1), .motor_in2(in2), .motor_en(en), .leds_piso(leds)
    );

    // Modelo de la cabina: posicion 0..260, pisos en 30, 130 y 230
    // (ventana de +-10 alrededor de cada piso), 1 unidad cada 8 ciclos
    integer pos = 130;
    integer div = 0;

    always @(posedge clk) begin
        div = div + 1;
        if (div >= 8) begin
            div = 0;
            if (en && in1 && !in2 && pos < 260)      pos = pos + 1;
            else if (en && in2 && !in1 && pos > 0)   pos = pos - 1;
        end
    end

    assign fc = { (pos >= 220 && pos <= 240),
                  (pos >= 120 && pos <= 140),
                  (pos >= 20  && pos <= 40) };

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

    // Cuenta cuantas veces entra en PARADA en cada piso
    integer p1 = 0, p2 = 0, p3 = 0;
    reg [1:0] prev_est = 2'd0;

    always @(posedge clk) begin
        if (dut.estado == S_PARADA && prev_est != S_PARADA) begin
            case (dut.ultimo_piso)
                2'd1: p1 = p1 + 1;
                2'd2: p2 = p2 + 1;
                2'd3: p3 = p3 + 1;
                default: ;
            endcase
        end
        prev_est <= dut.estado;
    end

    // Utilidades
    task esperar(input integer n);
        begin
            repeat (n) @(posedge clk);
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
        integer n;
        begin
            n = 0;
            while (dut.estado != est && n < max_ciclos) begin
                @(posedge clk);
                n = n + 1;
            end
            if (dut.estado != est) begin
                errors = errors + 1;
                $display("  FALLA: no llego al estado %0d (estado=%0d, t=%0t)",
                         est, dut.estado, $time);
            end
        end
    endtask

    task esperar_parada_en(input integer p, input integer max_ciclos);
        integer n;
        begin
            n = 0;
            while (!(dut.estado == S_PARADA && dut.ultimo_piso == p) && n < max_ciclos) begin
                @(posedge clk);
                n = n + 1;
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

    // Secuencia de pruebas
    initial begin
        $dumpfile("tb_ascensor.vcd");
        $dumpvars(0, tb_ascensor);

        $display("== 1) Arranque con la cabina en el piso 2");
        esperar(400);
        check(dut.estado == S_IDLE, "arranca en reposo");
        check(dut.ultimo_piso == 2, "lee el piso 2 de los sensores");
        check(!en && !in1 && !in2, "motor apagado");

        $display("== 2) Cola: subir al 3 y, en camino, pedir el 1");
        p1 = 0; p2 = 0; p3 = 0;
        pulsar_piso(2);
        pulsar_piso(0);
        esperar_parada_en(3, 3000);
        check(pos >= 220 && pos <= 240, "se detiene en el piso 3");
        check(dut.pending[0] == 1'b1, "la peticion del piso 1 sigue guardada");
        esperar_parada_en(1, 4000);
        esperar(3);
        check(pos >= 20 && pos <= 40, "termina en el piso 1");
        check(p3 == 1 && p1 == 1, "una parada en el 3 y una en el 1");
        check(p2 == 0, "pasa por el piso 2 sin detenerse");
        esperar_estado(S_IDLE, 1000);

        $display("== 3) Parada en un piso intermedio");
        p1 = 0; p2 = 0; p3 = 0;
        pulsar_piso(2);
        esperar(100);
        pulsar_piso(1);
        esperar_parada_en(2, 3000);
        check(pos >= 120 && pos <= 140, "se detiene primero en el piso 2");
        check(dut.pending[2] == 1'b1, "el piso 3 sigue pendiente");
        esperar_parada_en(3, 3000);
        esperar(3);
        check(p2 == 1 && p3 == 1, "una parada en el 2 y luego una en el 3");
        esperar_estado(S_IDLE, 1000);

        $display("== 4) Pedir el piso en el que ya esta");
        pulsar_piso(2);
        esperar(300);
        check(dut.estado == S_IDLE && dut.pending == 3'b000, "no se mueve y no guarda la peticion");
        check(!en && !in1 && !in2, "motor apagado");

        $display("== 5) Peticion del piso actual durante la parada");
        pulsar_piso(0);
        esperar_parada_en(1, 5000);
        pulsar_piso(0);
        esperar_estado(S_IDLE, 1000);
        esperar(300);
        check(dut.estado == S_IDLE && dut.pending == 3'b000, "se descarta y no vuelve a moverse");

        if (errors == 0) $display("\n*** ASCENSOR (etapa 5): TODAS LAS PRUEBAS PASARON ***");
        else             $display("\n*** ASCENSOR (etapa 5): %0d ERRORES ***", errors);
        $finish;
    end

    // Seguridad: corta la simulacion si algo se cuelga
    initial begin
        #20_000_000;
        $display("TIMEOUT GLOBAL");
        $finish;
    end

endmodule
