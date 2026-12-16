// esp-idf-sys 0.39 / embuild 0.33：Sysbuild 模块已移除，
// 工程侧只需把 esp-idf-sys propagate 出来的链接参数转发给最终二进制。
fn main() {
    embuild::build::LinkArgs::output_propagated("ESP_IDF").unwrap();
}