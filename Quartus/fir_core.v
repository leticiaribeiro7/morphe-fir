// =============================================================================
// fir_core_multijanela.v -- Núcleo FIR com Seleção de 4 Janelas e Bypass (SW)
// Suporta Janelas: Retangular (00), Hamming (01), Hanning (10), Blackman (11)
// =============================================================================
// Arquitetura sequencial (MAC): UM multiplicador percorre os NUM_TAPS taps, um
// por ciclo de clock, em pipeline:
//
//   ciclo k   : endereços  -> ROM de coeficientes (h[i]) e RAM do histórico (x[n-i])
//   ciclo k+1 : h[i] e x[n-i] lidos (registrados)  -> multiplicador
//   ciclo k+2 : produto registrado                 -> acumulador
//   ciclo k+3 : acc += produto              (Q30.32, sem descartar nada)
//   no fim    : y = sat32( (acc + 2^15) >>> 16 )   (volta a Q15.16, 1 arredondamento)
//
// Fazer as multiplicações num único ciclo não fecha a 50 MHz (com 103 taps o
// Quartus já mediu 42,6 MHz) e gastaria todos os DSPs. Em lote, com 407 taps
// (fp = 3000 Hz, f_stop = 3500 Hz), são ~413 ciclos por amostra, ~8,5 ms por
// bloco de 1024 a 50 MHz: sobra tempo.
//
// A conta, com x e h em Q15.16 (o produto sai em Q30.32):
//   y[n] = sat32( ( Σ_i x[n-i] * h[i]  +  2^15 ) >>> 16 ),  i = 0 .. NUM_TAPS-1
// Os produtos são somados inteiros e o resultado volta a Q15.16 UMA vez, no
// fim, arredondando ao mais próximo (soma meio LSB e desloca), como o resto do
// Morphe faz (docs/PRECISAO-NUMERICA.md). Truncar cada produto (>>> 16) daria
// um viés de -0,5 LSB por tap, que se acumula: ~-5e-4 com 71 taps.
//
// Protocolo com o fir.v: pulso em sample_valid com x_in = x[n]; NUM_TAPS + 4
// ciclos depois, y_valid pulsa um ciclo com y_out = y[n] (y_out fica estável
// até a próxima amostra).
//
// O histórico x[n-i] fica num buffer circular de 2^ceil(log2(NUM_TAPS))
// posições. Ele não zera no reset (é RAM): quem garante x[n] = 0 para n < 0 é o
// HPS, que manda um bloco de zeros antes do arquivo (processa_fir_hps.c).

`timescale 1 ns / 1 ps

module fir_core_multijanela #(
    parameter DATA_WIDTH = 32,
    parameter NUM_TAPS   = 407    // padrao; o ghrd_top.v passa FIR_NUM_TAPS
)(
    input  wire                         clk,
    input  wire                         reset_n,
    input  wire                         sample_valid,  // pulso: x_in tem uma amostra nova
    input  wire [1:0]                   janela_sel,    // Conectado aos SW[2:1]
    input  wire                         filter_enable, // Conectado ao SW[0]
    input  wire signed [DATA_WIDTH-1:0] x_in,          // Amostra Q15.16
    output reg  signed [DATA_WIDTH-1:0] y_out,         // Saida Q15.16
    output reg                          y_valid        // pulso: y_out pronto
);

    localparam BUF_BITS  = (NUM_TAPS <= 2) ? 1 : $clog2(NUM_TAPS);
    localparam TAP_BITS  = BUF_BITS;
    localparam [TAP_BITS-1:0] ULTIMO_TAP = NUM_TAPS - 1;

    // Acumulador de 72 bits: cada produto tem até 63 bits + sinal, e a soma de
    // até 2^BUF_BITS deles cabe com folga (no caso real, |h| < 1, sobra muito).
    localparam ACC_W = 72;
    localparam signed [ACC_W-1:0] MAX_Q1516 = 2147483647;
    localparam signed [ACC_W-1:0] MIN_Q1516 = -72'sd2147483648;
    localparam signed [ACC_W-1:0] MEIO_LSB  = 72'sd32768;     // 2^15
    localparam signed [ACC_W-1:0] ZERO_ACC  = 72'sd0;         // com sinal: um {N{1'b0}} aqui
                                                              // tornaria a soma sem sinal e o
                                                              // prod negativo viraria positivo

    // -------------------------------------------------------------------------
    // 1. Quatro ROMs de coeficientes (Q15.16), leitura registrada
    // -------------------------------------------------------------------------
    reg signed [DATA_WIDTH-1:0] h_retangular [0:NUM_TAPS-1];
    reg signed [DATA_WIDTH-1:0] h_hamming    [0:NUM_TAPS-1];
    reg signed [DATA_WIDTH-1:0] h_hanning    [0:NUM_TAPS-1];
    reg signed [DATA_WIDTH-1:0] h_blackman   [0:NUM_TAPS-1];

    initial begin
        $readmemh("coef_retangular.hex", h_retangular);
        $readmemh("coef_hamming.hex",    h_hamming);
        $readmemh("coef_hanning.hex",    h_hanning);
        $readmemh("coef_blackman.hex",   h_blackman);
    end

    // -------------------------------------------------------------------------
    // 2. Histórico x[n-i]: buffer circular em RAM, leitura registrada
    // -------------------------------------------------------------------------
    reg signed [DATA_WIDTH-1:0] hist [0:(1<<BUF_BITS)-1];
    integer k;
    initial for (k = 0; k < (1<<BUF_BITS); k = k + 1) hist[k] = {DATA_WIDTH{1'b0}};

    reg  [BUF_BITS-1:0] wp;          // posição de x[n] (a amostra mais nova)
    reg  [TAP_BITS-1:0] tap;         // i do tap sendo endereçado
    wire [BUF_BITS-1:0] rd_addr = wp - tap;   // posição de x[n-i] (volta sozinha: módulo 2^BUF_BITS)

    reg  [1:0] sel_q;                // chaves travadas no início de cada amostra
    reg        en_q;
    reg  signed [DATA_WIDTH-1:0] x_novo;

    reg  signed [DATA_WIDTH-1:0] x_rd, h_r0, h_r1, h_r2, h_r3;
    reg  signed [63:0] prod;
    reg  signed [ACC_W-1:0] acc;
    wire signed [ACC_W-1:0] acc_q1516 = (acc + MEIO_LSB) >>> 16;   // Q30.32 -> Q15.16 arredondado

    reg  rodando;                    // endereçando taps
    reg  v1, v2, v3;                 // validade de cada estágio do pipeline
    reg  u1, u2, u3;                 // marca do último tap em cada estágio

    // Leituras síncronas (inferem M10K): ROMs e RAM do histórico
    always @(posedge clk) begin
        h_r0 <= h_retangular[tap];
        h_r1 <= h_hamming[tap];
        h_r2 <= h_hanning[tap];
        h_r3 <= h_blackman[tap];
        x_rd <= hist[rd_addr];
        if (sample_valid && !rodando)
            hist[wp + 1'b1] <= x_in;
    end

    reg signed [DATA_WIDTH-1:0] h_sel;
    always @(*) begin
        case (sel_q)
            2'b00:   h_sel = h_r0;
            2'b01:   h_sel = h_r1;
            2'b10:   h_sel = h_r2;
            default: h_sel = h_r3;
        endcase
    end

    // -------------------------------------------------------------------------
    // 3. Controle e pipeline MAC
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            wp      <= {BUF_BITS{1'b0}};
            tap     <= {TAP_BITS{1'b0}};
            sel_q   <= 2'b00;
            en_q    <= 1'b0;
            x_novo  <= {DATA_WIDTH{1'b0}};
            rodando <= 1'b0;
            {v1, v2, v3} <= 3'b000;
            {u1, u2, u3} <= 3'b000;
            prod    <= 64'sd0;
            acc     <= ZERO_ACC;
            y_out   <= {DATA_WIDTH{1'b0}};
            y_valid <= 1'b0;
        end else begin
            y_valid <= 1'b0;

            // Estágio 0: amostra nova -> grava no histórico e começa pelos taps
            if (sample_valid && !rodando) begin
                wp      <= wp + 1'b1;       // a escrita (acima) foi em wp+1
                tap     <= {TAP_BITS{1'b0}};
                sel_q   <= janela_sel;
                en_q    <= filter_enable;
                x_novo  <= x_in;
                rodando <= 1'b1;
            end else if (rodando) begin
                // endereça o tap 'tap' (a leitura sai no próximo ciclo)
                if (tap == ULTIMO_TAP) rodando <= 1'b0;
                else                   tap     <= tap + 1'b1;
            end

            // Estágio 1: x_rd e h_r* chegam um ciclo depois do endereço
            v1 <= rodando;
            u1 <= rodando && (tap == ULTIMO_TAP);

            // Estágio 2: multiplica
            v2 <= v1;
            u2 <= u1;
            if (v1) prod <= $signed(x_rd) * $signed(h_sel);

            // Estágio 3: acumula o produto inteiro, em Q30.32 (o primeiro tap zera o acumulador)
            v3 <= v2;
            u3 <= v2 && u2;
            if (v2) acc <= ((v3 && !u3) ? acc : ZERO_ACC) + {{(ACC_W-64){prod[63]}}, prod};   // prod com o sinal estendido

            // Estágio 4: arredonda para Q15.16, satura e entrega
            if (v3 && u3) begin
                if (!en_q)
                    y_out <= x_novo;                 // Bypass: Filtro desligado (SW[0] = 0)
                else if (acc_q1516 > MAX_Q1516)
                    y_out <= 32'sh7FFFFFFF;          // Filtro ligado: resultado saturado
                else if (acc_q1516 < MIN_Q1516)
                    y_out <= 32'sh80000000;
                else
                    y_out <= acc_q1516[31:0];
                y_valid <= 1'b1;
            end
        end
    end

endmodule
