`timescale 1ns/1ps
// Reloj "lento": CLK_HZ=10000 y DEAD_MS=5 -> el tiempo muerto es de 50 ciclos.
// Las entradas cambian en el flanco de bajada para evitar carreras con el DUT.
module tb_puente_h;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg  rst_n = 1'b0;
    reg  sube  = 1'b0;
    reg  baja  = 1'b0;
    wire in1, in2, en;

    integer errors = 0;
    reg [1:0] prev = 2'b00;

    puente_h #(.CLK_HZ(10000), .DEAD_MS(5)) dut (
        .clk(clk), .rst_n(rst_n), .sube(sube), .baja(baja),
        .in1(in1), .in2(in2), .en(en)
    );

    // Monitores permanentes de seguridad
    always @(posedge clk) begin
        if (in1 && in2) begin
            errors = errors + 1;
            $display("ERROR: IN1 e IN2 activos a la vez (t=%0t)", $time);
        end
        if ((prev == 2'b10 && {in1, in2} == 2'b01) ||
            (prev == 2'b01 && {in1, in2} == 2'b10)) begin
            errors = errors + 1;
            $display("ERROR: inversion directa sin tiempo muerto (t=%0t)", $time);
        end
        prev <= {in1, in2};
    end

    task esperar(input integer n);
        begin
            repeat (n) @(negedge clk);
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

    initial begin
        $dumpfile("tb_puente_h.vcd");
        $dumpvars(0, tb_puente_h);

        $display("== 1) Reset");
        esperar(5);
        check(!in1 && !in2 && !en, "todo apagado durante el reset");
        rst_n = 1'b1;
        esperar(5);
        check(!in1 && !in2 && !en, "todo apagado tras soltar el reset");

        $display("== 2) Subir desde reposo (espera el tiempo muerto)");
        sube = 1'b1;
        esperar(10);
        check(!in1 && !in2, "no arranca antes del tiempo muerto");
        esperar(50);
        check(in1 && !in2 && en, "sube: IN1=1, IN2=0, EN=1");

        $display("== 3) Invertir a bajar");
        sube = 1'b0; baja = 1'b1;
        esperar(3);
        check(!in1 && !in2 && !en, "corte inmediato al pedir la inversion");
        esperar(27);
        check(!in1 && !in2 && !en, "sigue apagado durante el tiempo muerto");
        esperar(40);
        check(!in1 && in2 && en, "baja: IN1=0, IN2=1, EN=1");

        $display("== 4) Parada");
        baja = 1'b0;
        esperar(3);
        check(!in1 && !in2 && !en, "la parada es inmediata");

        $display("== 5) Pedido simultaneo de subir y bajar");
        sube = 1'b1; baja = 1'b1;
        esperar(80);
        check(!in1 && !in2 && !en, "si piden ambos, no se activa nada");

        $display("== 6) Subir y luego pedir ambos");
        sube = 1'b1; baja = 1'b0;
        esperar(60);
        check(in1 && !in2, "subiendo");
        baja = 1'b1;
        esperar(3);
        check(!in1 && !in2 && !en, "al pedir ambos, se apaga de inmediato");
        sube = 1'b0; baja = 1'b0;
        esperar(5);

        $display("== 7) Reset con el motor en marcha");
        sube = 1'b1;
        esperar(60);
        check(in1 && en, "subiendo antes del reset");
        rst_n = 1'b0;
        esperar(3);
        check(!in1 && !in2 && !en, "el reset apaga el motor");

        if (errors == 0) $display("\n*** PUENTE_H: TODAS LAS PRUEBAS PASARON ***");
        else             $display("\n*** PUENTE_H: %0d ERRORES ***", errors);
        $finish;
    end

endmodule
