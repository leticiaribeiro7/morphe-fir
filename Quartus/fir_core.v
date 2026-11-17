// =============================================================================
// fir_core_multijanela.v -- Núcleo FIR com Seleção de 4 Janelas e Bypass (SW)
// Suporta Janelas: Retangular (00), Hamming (01), Hanning (10), Blackman (11)
// =============================================================================
// amostras sao enviadas pelo hps e recebidas aqui pra fazer os calculos. executa amostra a amostra a cada ciclo de clock

`timescale 1 ns / 1 ps

module fir_core_multijanela #(
    parameter DATA_WIDTH = 32,
    parameter NUM_TAPS   = 31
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
    reg signed [DATA_WIDTH-1:0] h_atual;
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
            
            mult_result = $signed(shift_reg[i]) * $signed(h_atual);
            accum = accum + (mult_result >>> 16);
        end
    end

    // 4. Estágio de Saída com Bypass (Filter On/Off) e Saturação
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            y_out <= {DATA_WIDTH{1'b0}};
        end else if (sample_valid) begin
            if (!filter_enable) begin
                // Bypass: Filtro desligado (SW[0] = 0)
                y_out <= x_in;
            end else begin
                // Filtro ligado: Aplica resultado saturado
                if (accum > MAX_Q1516)
                    y_out <= 32'h7FFFFFFF;
                else if (accum < MIN_Q1516)
                    y_out <= 32'h80000000;
                else
                    y_out <= accum[31:0];
            end
        end
    end

endmodule