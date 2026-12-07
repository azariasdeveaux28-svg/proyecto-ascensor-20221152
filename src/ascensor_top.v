// ascensor_top - ETAPA 8: display de 7 segmentos, LEDs de paro y fallo (top final)
//  - seg muestra el piso (1, 2, 3), "-" si aun no lo conoce y "E" en fallo.
//  - led_paro parpadea despacio (1 Hz) en paro; led_fallo parpadea rapido (4 Hz) en fallo.
//  - SEG_ACTIVE_LOW = 1 invierte los segmentos (display de anodo comun).
module ascensor_top #(
    parameter CLK_HZ          = 50_000_000, // reloj de la placa
    parameter DEBOUNCE_MS     = 10,         // botones
    parameter FC_DEBOUNCE_MS  = 5,          // finales de carrera
    parameter DWELL_MS        = 1000,       // espera al llegar a un piso
    parameter DEAD_MS         = 50,         // tiempo muerto del puente H
    parameter MOVE_TIMEOUT_MS = 10000,      // maximo por tramo antes de FALLO
    parameter FC_ACTIVE_LOW   = 0,          // 1 si los finales de carrera son activos en bajo
    parameter SEG_ACTIVE_LOW  = 0           // 1 si el display es anodo comun
)(
    input  wire        clk,
    input  wire [2:0]  btn_piso,         // activos en BAJO: [0]=P1, [1]=P2, [2]=P3
    input  wire        btn_paro,         // activo en BAJO: paro (alterna)
    input  wire        btn_reset,        // activo en BAJO: reinicia el sistema
    input  wire [2:0]  fin_carrera,      // [0]=P1, [1]=P2, [2]=P3
    output wire        motor_in1,        // subir
    output wire        motor_in2,        // bajar
    output wire        motor_en,
    output wire [2:0]  leds_piso,        // piso actual (one-hot)
    output wire        led_paro,         // parpadeo lento en paro
    output wire        led_fallo,        // parpadeo rapido en fallo
    output wire [6:0]  seg               // {a,b,c,d,e,f,g}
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
    wire       paro_pulse;
    wire       rst_lvl;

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

    debounce #(.CLK_HZ(CLK_HZ), .DEBOUNCE_MS(DEBOUNCE_MS), .ACTIVE_LOW(1)) u_paro (
        .clk(clk), .rst_n(por_n), .in(btn_paro),
        .level(), .pulse(paro_pulse));

    debounce #(.CLK_HZ(CLK_HZ), .DEBOUNCE_MS(DEBOUNCE_MS), .ACTIVE_LOW(1)) u_rst (
        .clk(clk), .rst_n(por_n), .in(btn_reset),
        .level(rst_lvl), .pulse());

    // Reset del sistema = encendido OR boton de reset
    reg sys_rst_n = 1'b0;
    always @(posedge clk) sys_rst_n <= por_n & ~rst_lvl;

    // Piso segun finales de carrera (0 = entre pisos)
    wire [1:0] piso_det = fc[0] ? 2'd1 :
                          fc[1] ? 2'd2 :
                          fc[2] ? 2'd3 : 2'd0;

    // Dos finales de carrera activos a la vez = falla de sensores
    wire fc_multi = (fc[0] & fc[1]) | (fc[0] & fc[2]) | (fc[1] & fc[2]);

    // ------------------------------------------------------------------
    // Tiempos y estados
    // ------------------------------------------------------------------
    localparam integer T_SETTLE = (CLK_HZ / 1000) * (FC_DEBOUNCE_MS * 2 + 2);
    localparam integer T_DWELL  = (CLK_HZ / 1000) * DWELL_MS;
    localparam integer T_MOVE   = (CLK_HZ / 1000) * MOVE_TIMEOUT_MS;

    localparam [2:0] S_INIT   = 3'd0,  // espera a que los sensores se estabilicen
                     S_HOMING = 3'd1,  // baja hasta encontrar un piso
                     S_IDLE   = 3'd2,
                     S_SUBE   = 3'd3,
                     S_BAJA   = 3'd4,
                     S_PARADA = 3'd5,  // espera en el piso
                     S_FALLO  = 3'd6;  // solo se sale con reset

    reg [2:0]  estado;
    reg [1:0]  ultimo_piso;     // 0 = desconocido, 1..3
    reg        dir_up;          // ultima direccion de viaje
    reg        salio;           // ya abandono el piso de origen
    reg        paro;            // paro enclavado (congela el estado)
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
        if (!sys_rst_n) begin
            estado      <= S_INIT;
            ultimo_piso <= 2'd0;
            dir_up      <= 1'b1;
            salio       <= 1'b0;
            paro        <= 1'b0;
            pending     <= 3'b000;
            tmr         <= 32'd0;
        end else begin
            // Las peticiones se guardan siempre, tambien durante el paro
            pend_n = pending | btn_pulse;

            if (paro_pulse) paro <= ~paro;

            if (fc_multi && estado != S_FALLO) begin
                estado <= S_FALLO;
                tmr    <= 32'd0;
            end else if (!paro) begin
                if (piso_det != 2'd0) ultimo_piso <= piso_det;
                tmr <= tmr + 1'b1;

                case (estado)
                    // -------------------------------------------------
                    S_INIT: begin
                        if (tmr >= T_SETTLE) begin
                            tmr <= 32'd0;
                            if (piso_det != 2'd0) estado <= S_IDLE;    // arranca en el piso real
                            else                  estado <= S_HOMING;  // entre pisos: busca uno
                        end
                    end

                    // -------------------------------------------------
                    // Baja hasta el primer final de carrera que encuentre
                    S_HOMING: begin
                        if (piso_det != 2'd0) begin
                            estado <= S_PARADA;
                            tmr    <= 32'd0;
                        end else if (tmr >= T_MOVE) begin
                            estado <= S_FALLO;
                            tmr    <= 32'd0;
                        end
                    end

                    // -------------------------------------------------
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

                    // -------------------------------------------------
                    // Al llegar a un piso nuevo reinicia el timeout del tramo y
                    // para si hay peticion ahi o si es el tope
                    S_SUBE: begin
                        if (piso_det != 2'd0 && salio) begin
                            salio <= 1'b0;
                            tmr   <= 32'd0;
                            if (pend_n[piso_det - 1'b1] || piso_det == 2'd3) begin
                                pend_n[piso_det - 1'b1] = 1'b0;
                                estado <= S_PARADA;
                            end
                        end else begin
                            if (piso_det == 2'd0) salio <= 1'b1;
                            if (tmr >= T_MOVE) begin
                                estado <= S_FALLO;
                                tmr    <= 32'd0;
                            end
                        end
                    end

                    S_BAJA: begin
                        if (piso_det != 2'd0 && salio) begin
                            salio <= 1'b0;
                            tmr   <= 32'd0;
                            if (pend_n[piso_det - 1'b1] || piso_det == 2'd1) begin
                                pend_n[piso_det - 1'b1] = 1'b0;
                                estado <= S_PARADA;
                            end
                        end else begin
                            if (piso_det == 2'd0) salio <= 1'b1;
                            if (tmr >= T_MOVE) begin
                                estado <= S_FALLO;
                                tmr    <= 32'd0;
                            end
                        end
                    end

                    // -------------------------------------------------
                    S_PARADA: begin
                        if (tmr >= T_DWELL) begin
                            tmr    <= 32'd0;
                            estado <= S_IDLE;
                        end
                    end

                    // -------------------------------------------------
                    S_FALLO: begin
                        // Motor apagado. Solo se sale con el boton de reset.
                    end

                    default: estado <= S_FALLO;
                endcase
            end

            pending <= pend_n;
        end
    end

    // ------------------------------------------------------------------
    // Motor (a traves del puente H protegido)
    // ------------------------------------------------------------------
    wire quiere_sube = (estado == S_SUBE) & ~paro;
    wire quiere_baja = ((estado == S_BAJA) | (estado == S_HOMING)) & ~paro;

    puente_h #(.CLK_HZ(CLK_HZ), .DEAD_MS(DEAD_MS)) u_puente (
        .clk(clk), .rst_n(sys_rst_n),
        .sube(quiere_sube), .baja(quiere_baja),
        .in1(motor_in1), .in2(motor_in2), .en(motor_en));

    // ------------------------------------------------------------------
    // Parpadeos (derivados de CLK_HZ): lento = 1 Hz, rapido = 4 Hz
    // ------------------------------------------------------------------
    localparam integer T_BL_LENTO  = CLK_HZ / 2;   // medio periodo
    localparam integer T_BL_RAPIDO = CLK_HZ / 8;   // medio periodo

    reg [31:0] cnt_bl_l = 32'd0;
    reg [31:0] cnt_bl_r = 32'd0;
    reg        bl_l     = 1'b0;
    reg        bl_r     = 1'b0;

    always @(posedge clk) begin
        if (cnt_bl_l >= T_BL_LENTO - 1) begin
            cnt_bl_l <= 32'd0;
            bl_l     <= ~bl_l;
        end else begin
            cnt_bl_l <= cnt_bl_l + 1'b1;
        end

        if (cnt_bl_r >= T_BL_RAPIDO - 1) begin
            cnt_bl_r <= 32'd0;
            bl_r     <= ~bl_r;
        end else begin
            cnt_bl_r <= cnt_bl_r + 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // LEDs y display
    // ------------------------------------------------------------------
    assign led_paro  = paro & bl_l;
    assign led_fallo = (estado == S_FALLO) & bl_r;

    assign leds_piso = (ultimo_piso == 2'd1) ? 3'b001 :
                       (ultimo_piso == 2'd2) ? 3'b010 :
                       (ultimo_piso == 2'd3) ? 3'b100 : 3'b000;

    // {a,b,c,d,e,f,g} activo en alto
    function [6:0] dec7;
        input [1:0] p;
        input       fallo;
        begin
            if (fallo)
                dec7 = 7'b1001111;       // "E"
            else begin
                case (p)
                    2'd1:    dec7 = 7'b0110000;  // "1"
                    2'd2:    dec7 = 7'b1101101;  // "2"
                    2'd3:    dec7 = 7'b1111001;  // "3"
                    default: dec7 = 7'b0000001;  // "-" (piso desconocido)
                endcase
            end
        end
    endfunction

    wire [6:0] seg_alto = dec7(ultimo_piso, estado == S_FALLO);
    assign seg = SEG_ACTIVE_LOW ? ~seg_alto : seg_alto;

endmodule
