// debounce: sincroniza (2 FF), filtra rebotes y entrega nivel limpio activo en
// ALTO mas un pulso de 1 ciclo cuando la entrada pasa a activa.
module debounce #(
    parameter CLK_HZ      = 50_000_000,
    parameter DEBOUNCE_MS = 10,
    parameter ACTIVE_LOW  = 1            // 1: activo en bajo, 0: activo en alto
)(
    input  wire clk,
    input  wire rst_n,                   // reset asincrono, activo en bajo
    input  wire in,
    output reg  level,
    output wire pulse
);

    localparam integer MAX = (CLK_HZ / 1000) * DEBOUNCE_MS;
    localparam integer W   = $clog2(MAX + 1);

    reg s0, s1;
    wire norm = ACTIVE_LOW ? ~s1 : s1;

    reg [W-1:0] cnt;
    reg         level_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s0      <= ACTIVE_LOW ? 1'b1 : 1'b0;
            s1      <= ACTIVE_LOW ? 1'b1 : 1'b0;
            cnt     <= {W{1'b0}};
            level   <= 1'b0;
            level_d <= 1'b0;
        end else begin
            s0      <= in;
            s1      <= s0;
            level_d <= level;

            if (norm == level) begin
                cnt <= {W{1'b0}};
            end else if (cnt >= MAX - 1) begin
                level <= norm;
                cnt   <= {W{1'b0}};
            end else begin
                cnt <= cnt + 1'b1;
            end
        end
    end

    assign pulse = level & ~level_d;

endmodule
