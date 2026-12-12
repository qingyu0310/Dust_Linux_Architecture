/**
 * @file shell.hpp
 * @author qingyu
 * @brief Linux 调试台：终端命令分发和日志发送驱动
 * @version 0.2
 * @date 2026-10-12
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <cstddef>
#include <string>

namespace debug
{

/**
 * @brief 保留 Shell 命令分发边界，Linux 使用 stdin 输入、stderr 输出
 */
class Shell
{
public:
	using StopCheck = bool (*)();
    using Service   = void (*)();
    using LineGate  = bool (*)(uint8_t*);               	// 行提交前门禁：返回 true 表示已拦截/消费

    void ProcessLine(uint8_t* line);

    static void PrintHelp();                            	// 遍历命令表，每族一行

    /**
     * @brief 逐字编辑命令，在命令之间检查停止并推进日志服务
     * @param buffer 输入字节，调用期间保持有效
     * @param size 字节数量
     * @param stopping 可选停止查询，收到停止后不执行后续命令
     * @param between_commands 可选服务回调，命令结束且锁释放后执行
     */
    void ProcessInput(const char* buffer, size_t size, StopCheck stopping = nullptr, Service between_commands = nullptr);

    void DiscardLine();                                 	// 丢掉未提交的半行（换输入源时用）
    void SetRedraw(bool on) { redraw_ = on; }           	// 是否让日志后端在终端重绘输入行
    void SetLineGate(LineGate gate) { line_gate_ = gate; } 	// 设置行提交门禁（外部输入口准入用）

private:
    static constexpr size_t kHistorySize = 16;          	// 保留的历史命令条数

    bool ProcessChar(char ch);                          	// 处理回车、退格与光标按键
    void PushHistory(const std::string& command);       	// 提交成功的命令记入历史
    void HistoryPrev();                                 	// 上方向键：回看更早一条
    void HistoryNext();                                 	// 下方向键：回到更晚一条或草稿

    std::string line_;                                  	// 实际命令，独立于日志显示
    std::string escape_;                                	// 分次读取的终端按键序列

    std::string history_[kHistorySize];                 	// 已提交命令，按时间先后
    std::string history_draft_;                         	// 进入历史前未提交的半行
    size_t      history_count_ = 0;                     	// 已记录条数
    size_t      history_pos_   = 0;                     	// 当前查看位置，等于 count 表示草稿

    size_t cursor_       = 0;                          		// ASCII 命令光标
    bool   skip_lf_      = false;                       	// CRLF 只提交一次
    bool   discard_line_ = false;                       	// 超长命令丢弃至回车
    bool   redraw_       = true;                        	// 是否在终端重绘输入行（非终端输入源置 false）
    LineGate line_gate_  = nullptr;                     	// 可选行门禁（返回 true 跳过 ProcessLine）
};

} // namespace debug
