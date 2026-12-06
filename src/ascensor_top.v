// ascensor_top - ETAPA 5: cola de peticiones y paradas intermedias
//  - Los botones se guardan en `pending` aunque la cabina este en movimiento.
//  - Si hay una peticion en un piso por el que pasa, se detiene ahi.
//  - En reposo elige la direccion: sigue la ultima si hay peticiones en ambos lados.
//  - Al llegar a un piso espera DWELL_MS antes de atender lo siguiente.
//  Pendiente en etapas siguientes: homing, reset, paro, fallo, display.
module ascensor_top #(
    parameter CLK_HZ         = 50_000_000,
    parameter DEBOUNCE_MS    = 10,       // botones
    parameter FC_DEBOUNCE_MS = 5,        // finales de carrera
    parameter DWELL_MS       = 1000,     // espera al llegar a un piso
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

    // ------------------------------------------------------------------
    // Tiempos y estados
    // ------------------------------------------------------------------
    localparam integer T_DWELL = (CLK_HZ / 1000) * DWELL_MS;

    localparam [1:0] S_IDLE   = 2'd0,
                     S_SUBE   = 2'd1,
                     S_BAJA   = 2'd2,
                     S_PARADA = 2'd3;   // espera en el piso

    reg [1:0]  estado;
    reg [1:0]  ultimo_piso;     // 0 = desconocido, 1..3
    reg        dir_up;          // ultima direccion de viaje
    reg        salio;           // ya abandono el piso de origen
    reg [2:0]  pending;         // peticiones guardadas
    reg [2:0]  pend_n;          // variable temporal (bloqueante)
    reg [31:0] tmr;

    // Mascaras de pisos por encima / por debajo del piso actual
    reg [2:0] m_up, m_dn;
    always @(*) begin
        case (ultimo_piso)
            2'd1:    begin m_up = 3'b110; m_dn = 3'b000; end
            2'd2:    begin m_up = 3'b100; m_dn = 3'b001; end
            2'd3:    begin m_up = 3'b000; m_dn = 3'b011; end
            default: begin m_up = 3'b000; m_dn = 3'b000; end
        endcase
    end

    // ------------------------------------------------------------------
    // FSM
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!por_n) begin
            estado      <= S_IDLE;
            ultimo_piso <= 2'd0;
            dir_up      <= 1'b1;
            salio       <= 1'b0;
            pending     <= 3'b000;
            tmr         <= 32'd0;
        end else begin
            // Las peticiones se guardan siempre
            pend_n = pending | btn_pulse;

            if (piso_det != 2'd0) ultimo_piso <= piso_det;
            tmr <= tmr + 1'b1;

            case (estado)
                // -----------------------------------------------------
                S_IDLE: begin
                    tmr <= 32'd0;
                    // Una peticion del piso actual se descarta
                    if (ultimo_piso != 2'd0)
                        pend_n[ultimo_piso - 1'b1] = 1'b0;

                    if ((pend_n & m_up) != 3'b000 &&
                        ((pend_n & m_dn) == 3'b000 || dir_up)) begin
                        estado <= S_SUBE;
                        dir_up <= 1'b1;
                        salio  <= 1'b0;
                    end else if ((pend_n & m_dn) != 3'b000) begin
                        estado <= S_BAJA;
                        dir_up <= 1'b0;
                        salio  <= 1'b0;
                    end
                end

                // -----------------------------------------------------
                // Al llegar a un piso nuevo: para si hay peticion ahi o si es el tope
                S_SUBE: begin
                    if (piso_det == 2'd0) begin
                        salio <= 1'b1;
                    end else if (salio) begin
                        salio <= 1'b0;
                        if (pend_n[piso_det - 1'b1] || piso_det == 2'd3) begin
                            pend_n[piso_det - 1'b1] = 1'b0;
                            estado <= S_PARADA;
                            tmr    <= 32'd0;
                        end
                    end
                end

                S_BAJA: begin
                    if (piso_det == 2'd0) begin
                        salio <= 1'b1;
                    end else if (salio) begin
                        salio <= 1'b0;
                        if (pend_n[piso_det - 1'b1] || piso_det == 2'd1) begin
                            pend_n[piso_det - 1'b1] = 1'b0;
                            estado <= S_PARADA;
                            tmr    <= 32'd0;
                        end
                    end
                end

                // -----------------------------------------------------
                S_PARADA: begin
                    if (tmr >= T_DWELL) begin
                        tmr    <= 32'd0;
                        estado <= S_IDLE;
                    end
                end

                default: estado <= S_IDLE;
            endcase

            pending <= pend_n;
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
