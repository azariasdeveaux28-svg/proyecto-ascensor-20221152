// puente_h: protege el puente H (o el modulo de reles).
//  - Nunca activa IN1 e IN2 a la vez (si piden ambos, apaga).
//  - Apagar es inmediato; para invertir el giro espera un tiempo muerto.
module puente_h #(
    parameter CLK_HZ  = 50_000_000,
    parameter DEAD_MS = 50
)(
    input  wire clk,
    input  wire rst_n,                   // reset sincrono, activo en bajo
    input  wire sube,
    input  wire baja,
    output wire in1,                     // IN1 = subir
    output wire in2,                     // IN2 = bajar
    output wire en
);

    localparam integer T_DEAD = (CLK_HZ / 1000) * DEAD_MS;
    localparam integer W      = $clog2(T_DEAD + 1);

    reg  [1:0]   aplicado;               // {in1, in2} realmente aplicado
    reg  [W-1:0] cnt;

    wire [1:0] deseado = (sube & ~baja) ? 2'b10 :
                         (baja & ~sube) ? 2'b01 : 2'b00;

    always @(posedge clk) begin
        if (!rst_n) begin
            aplicado <= 2'b00;
            cnt      <= {W{1'b0}};
        end else if (deseado == aplicado) begin
            cnt <= {W{1'b0}};
        end else if (aplicado != 2'b00) begin
            aplicado <= 2'b00;           // primero se corta (inmediato)
            cnt      <= {W{1'b0}};
        end else if (cnt >= T_DEAD - 1) begin
            aplicado <= deseado;         // pasado el tiempo muerto, se aplica
            cnt      <= {W{1'b0}};
        end else begin
            cnt <= cnt + 1'b1;
        end
    end

    assign in1 = aplicado[1];
    assign in2 = aplicado[0];
    assign en  = (aplicado != 2'b00);

endmodule
