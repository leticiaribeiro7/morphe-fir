// =============================================================================
// fir_core_multijanela.v -- Núcleo FIR com Seleção de 4 Janelas e Bypass (SW)
// Suporta Janelas: Retangular (00), Hamming (01), Hanning (10), Blackman (11)
// =============================================================================
// amostras sao enviadas pelo hps e recebidas aqui pra fazer os calculos. executa amostra a amostra a cada ciclo de clock

`timescale 1 ns / 1 ps

module fir_core_multijanela #(
    parameter DATA_WIDTH = 32,
    parameter NUM_TAPS   = 103    // padrao; o ghrd_top.v passa FIR_NUM_TAPS
)(
    input  wire                      clk,
    input  wire                      reset_n,
    input  wire                      sample_valid,
    input  wire [1:0]                janela_sel,   // Conectado aos SW[2:1]
    input  wire                      filter_enable,// Conectado ao SW[0]
    input  wire signed [DATA_WIDTH-1:0] x_in,       // Amostra Q15.16
    output reg  signed [DATA_WIDTH-1:0] y_out       // Saida Q15.16
);

    // 1. Quatro Tabelas de Coeficientes para as 4 Janelas (Q15.16)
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

    // 2. Registrador de Deslocamento (Shift Register)
    reg signed [DATA_WIDTH-1:0] shift_reg [0:NUM_TAPS-1];
    integer i;

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (i = 0; i < NUM_TAPS; i = i + 1) begin
                shift_reg[i] <= {DATA_WIDTH{1'b0}}; // atribui 0 a n < 0
            end
        end else if (sample_valid) begin
            shift_reg[0] <= x_in;
            for (i = 1; i < NUM_TAPS; i = i + 1) begin
                shift_reg[i] <= shift_reg[i-1];
            end
        end
    end

    // 3. Seleção do Coeficiente Ativo via MUX conforme os Switches
    //    y[n] = h[0]*x[n] + h[1]*x[n-1] + ... + h[N-1]*x[n-N+1]
    //    A amostra nova (x_in) entra direto no tap 0; shift_reg[i-1] guarda x[n-i].
    //    Assim a saída já corresponde à amostra que está em x_in, sem atraso extra.
    reg signed [DATA_WIDTH-1:0] h_atual;
    reg signed [DATA_WIDTH-1:0] x_tap;
    reg signed [63:0] accum;
    reg signed [63:0] mult_result;

    localparam signed [63:0] MAX_Q1516 = 64'sd2147483647;
    localparam signed [63:0] MIN_Q1516 = -64'sd2147483648;

    always @(*) begin
        accum = 64'sd0;
        for (i = 0; i < NUM_TAPS; i = i + 1) begin
            case (janela_sel)
                2'b00: h_atual = h_retangular[i];
                2'b01: h_atual = h_hamming[i];
                2'b10: h_atual = h_hanning[i];
                2'b11: h_atual = h_blackman[i];
                default: h_atual = h_hamming[i];
            endcase

            // (índice protegido para não gerar shift_reg[-1] ao desenrolar o laço)
            x_tap = (i == 0) ? x_in : shift_reg[(i == 0) ? 0 : i - 1];

            mult_result = $signed(x_tap) * $signed(h_atual);
            accum = accum + (mult_result >>> 16);
        end
    end

    // 4. Saída combinacional com Bypass (Filter On/Off) e Saturação
    //    y_out vale y[n] enquanto x_in = x[n]; o fir.v grava y_out no mesmo
    //    estado (S_EXEC) em que pulsa sample_valid, antes do shift_reg andar.
    always @(*) begin
        if (!filter_enable)
            y_out = x_in;                    // Bypass: Filtro desligado (SW[0] = 0)
        else if (accum > MAX_Q1516)
            y_out = 32'sh7FFFFFFF;           // Filtro ligado: resultado saturado
        else if (accum < MIN_Q1516)
            y_out = 32'sh80000000;
        else
            y_out = accum[31:0];
    end

endmodule
