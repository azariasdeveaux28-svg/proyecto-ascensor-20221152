`timescale 1ns/1ps
// Reloj "lento": CLK_HZ=10000 y DEBOUNCE_MS=5 -> el filtro cuenta 50 ciclos.
module tb_debounce;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg  rst_n = 1'b0;
    reg  in    = 1'b1;          // boton activo en bajo: 1 = suelto
    wire level, pulse;

    integer errors = 0;
    integer pulses = 0;

    debounce #(.CLK_HZ(10000), .DEBOUNCE_MS(5), .ACTIVE_LOW(1)) dut (
        .clk(clk), .rst_n(rst_n), .in(in), .level(level), .pulse(pulse)
    );

    always @(posedge clk) if (pulse) pulses = pulses + 1;

    task esperar(input integer n);
        begin
            repeat (n) @(posedge clk);
        end
    endtask

    task check(input cond, input [8*50:1] msg);
        begin
            if (cond) $display("  ok   : %0s", msg);
            else begin
                errors = errors + 1;
                $display("  FALLA: %0s (t=%0t)", msg, $time);
            end
        end
    endtask

    initial begin
        $dumpfile("tb_debounce.vcd");
        $dumpvars(0, tb_debounce);

        esperar(5);
        rst_n = 1'b1;
        esperar(10);
        check(level == 1'b0, "en reposo level vale 0");

        // Rebotes cortos (menos de 50 ciclos) no deben contar
        in = 1'b0; esperar(10);
        in = 1'b1; esperar(10);
        in = 1'b0; esperar(10);
        in = 1'b1; esperar(100);
        check(level == 1'b0 && pulses == 0, "los rebotes cortos se ignoran");

        // Pulsacion estable
        in = 1'b0; esperar(100);
        check(level == 1'b1, "pulsacion estable: level pasa a 1");
        check(pulses == 1,   "se genera un solo pulso");

        esperar(200);
        check(pulses == 1, "sin pulsos extra mientras se mantiene");

        // Soltar con rebote
        in = 1'b1; esperar(10);
        in = 1'b0; esperar(10);
        in = 1'b1; esperar(100);
        check(level == 1'b0, "al soltar, level vuelve a 0");
        check(pulses == 1,   "soltar no genera pulso");

        if (errors == 0) $display("\n*** DEBOUNCE: TODAS LAS PRUEBAS PASARON ***");
        else             $display("\n*** DEBOUNCE: %0d ERRORES ***", errors);
        $finish;
    end

endmodule
