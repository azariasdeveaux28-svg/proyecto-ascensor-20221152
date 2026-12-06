// ascensor_top - ETAPA 4: FSM minima
//  - Lee el piso real de los 3 finales de carrera.
//  - Atiende UNA peticion: sube o baja hasta el piso pedido y se detiene.
//  - Ignora botones mientras se mueve y el piso actual.
//  Pendiente en etapas siguientes: cola, homing, reset, paro, fallo, display.
module ascensor_top #(
    parameter CLK_HZ         = 50_000_000,
    parameter DEBOUNCE_MS    = 10,       // botones
    parameter FC_DEBOUNCE_MS = 5,        // finales de carrera
    parameter DEAD_MS        = 50,       // tiempo muerto del puente H
    parameter FC_ACTIVE_LOW  = 0         // 1 si los finales de carrera son activos en bajo
)(
    input  wire        clk,
    input  wire [2:0]  btn_piso,         // activos en BAJO: [0]=P1, [1]=P2, [2]=P3
    input  wire [2:0]  fin_carrera,      // [0]=P1, [1]=P2, [2]=P3
    output wire        motor_in1,        // subir
    output wire        motor_in2,        // bajar
    output wire        motor_en,
    output wire [2:0]  leds_piso         // piso actual (one-hot)
);

    // ------------------------------------------------------------------
    // Reset de encendido
    // ------------------------------------------------------------------
    reg [3:0] por_cnt = 4'd0;
    reg       por_n   = 1'b0;

    always @(posedge clk) begin
        if (por_cnt != 4'hF) por_cnt <= por_cnt + 1'b1;
        por_n <= (por_cnt == 4'hF);
    end

    // ------------------------------------------------------------------
    // Entradas filtradas
    // ------------------------------------------------------------------
    wire [2:0] btn_pulse;
    wire [2:0] fc;

    genvar i;
    generate
        for (i = 0; i < 3; i = i + 1) begin : g_in
            debounce #(.CLK_HZ(CLK_HZ), .DEBOUNCE_MS(DEBOUNCE_MS), .ACTIVE_LOW(1)) u_btn (
                .clk(clk), .rst_n(por_n), .in(btn_piso[i]),
                .level(), .pulse(btn_pulse[i]));

            debounce #(.CLK_HZ(CLK_HZ), .DEBOUNCE_MS(FC_DEBOUNCE_MS), .ACTIVE_LOW(FC_ACTIVE_LOW)) u_fc (
                .clk(clk), .rst_n(por_n), .in(fin_carrera[i]),
                .level(fc[i]), .pulse());
        end
    endgenerate

    // Piso segun finales de carrera (0 = entre pisos)
    wire [1:0] piso_det = fc[0] ? 2'd1 :
                          fc[1] ? 2'd2 :
                          fc[2] ? 2'd3 : 2'd0;

    // Peticion: gana el piso mas bajo si llegan varias a la vez
    wire [1:0] pedido = btn_pulse[0] ? 2'd1 :
                        btn_pulse[1] ? 2'd2 :
                        btn_pulse[2] ? 2'd3 : 2'd0;

    // ------------------------------------------------------------------
    // FSM
    // ------------------------------------------------------------------
    localparam [1:0] S_IDLE = 2'd0,
                     S_SUBE = 2'd1,
                     S_BAJA = 2'd2;

    reg [1:0] estado;
    reg [1:0] ultimo_piso;     // 0 = desconocido, 1..3
    reg [1:0] destino;

    always @(posedge clk) begin
        if (!por_n) begin
            estado      <= S_IDLE;
            ultimo_piso <= 2'd0;
            destino     <= 2'd0;
        end else begin
            if (piso_det != 2'd0) ultimo_piso <= piso_det;

            case (estado)
                S_IDLE: begin
                    if (pedido != 2'd0 && ultimo_piso != 2'd0 && pedido != ultimo_piso) begin
                        destino <= pedido;
                        estado  <= (pedido > ultimo_piso) ? S_SUBE : S_BAJA;
                    end
                end

                // Se detiene al llegar al destino o, por seguridad, al tope
                S_SUBE: if (piso_det == destino || piso_det == 2'd3) estado <= S_IDLE;
                S_BAJA: if (piso_det == destino || piso_det == 2'd1) estado <= S_IDLE;

                default: estado <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Motor y LEDs
    // ------------------------------------------------------------------
    puente_h #(.CLK_HZ(CLK_HZ), .DEAD_MS(DEAD_MS)) u_puente (
        .clk(clk), .rst_n(por_n),
        .sube(estado == S_SUBE), .baja(estado == S_BAJA),
        .in1(motor_in1), .in2(motor_in2), .en(motor_en));

    assign leds_piso = (ultimo_piso == 2'd1) ? 3'b001 :
                       (ultimo_piso == 2'd2) ? 3'b010 :
                       (ultimo_piso == 2'd3) ? 3'b100 : 3'b000;

endmodule
