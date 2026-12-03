#ifndef MULTI_CHANNEL_H
#define MULTI_CHANNEL_H

#include <cstdint>
#include <map>
#include <vector>
#include <functional>
#include <algorithm>

namespace utc {

//==============================================================================
// 多信道管理器
//==============================================================================

class MultiChannelManager {
public:
    // 信道配置
    struct ChannelConfig {
        uint8_t channelId;
        double centerFrequencyMHz;
        double bandwidthMHz;
        uint32_t maxNodes;
        bool isActive;
        
        ChannelConfig() : channelId(0), centerFrequencyMHz(0), bandwidthMHz(0),
                          maxNodes(0), isActive(true) {}
    };
    
    MultiChannelManager() : m_numChannels(1) {}
    
    // 初始化多信道
    void Initialize(uint8_t numChannels, double baseFreqMHz, double channelBandwidthMHz) {
        m_numChannels = (numChannels > 8) ? 8 : std::max<uint8_t>(1, numChannels);
        m_channels.clear();
        m_nodeChannel.clear();
        for (uint8_t i = 0; i < m_numChannels; i++) {
            ChannelConfig cfg;
            cfg.channelId = i;
            cfg.centerFrequencyMHz = baseFreqMHz + i * channelBandwidthMHz;
            cfg.bandwidthMHz = channelBandwidthMHz;
            cfg.maxNodes = 0;
            cfg.isActive = true;
            m_channels.push_back(cfg);
        }
    }
    
    // 分配节点到信道（基于NodeID哈希）
    uint8_t AssignChannel(uint16_t nodeId) {
        if (m_numChannels <= 1) return 0;
        return nodeId % m_numChannels;
    }
    
    // 获取节点的当前信道
    uint8_t GetNodeChannel(uint16_t nodeId) {
        auto it = m_nodeChannel.find(nodeId);
        if (it != m_nodeChannel.end()) {
            return it->second;
        }
        uint8_t ch = AssignChannel(nodeId);
        m_nodeChannel[nodeId] = ch;
        return ch;
    }
    
    // 切换节点信道
    bool SwitchNodeChannel(uint16_t nodeId, uint8_t newChannel) {
        if (newChannel >= m_numChannels) return false;
        uint8_t oldChannel = GetNodeChannel(nodeId);
        if (oldChannel == newChannel) return true;
        m_nodeChannel[nodeId] = newChannel;
        if (m_switchCallback) {
            m_switchCallback(nodeId, oldChannel, newChannel);
        }
        return true;
    }
    
    // 获取信道统计
    void GetChannelStats(std::map<uint8_t, uint32_t>& nodeCounts) const {
        nodeCounts.clear();
        for (const auto& kv : m_nodeChannel) {
            nodeCounts[kv.second]++;
        }
    }
    
    // 获取信道数
    uint8_t GetNumChannels() const { return m_numChannels; }
    
    // 获取信道配置
    const ChannelConfig& GetChannelConfig(uint8_t chId) const {
        static ChannelConfig empty;
        if (chId < m_channels.size()) {
            return m_channels[chId];
        }
        return empty;
    }
    
    // 设置信道切换回调
    typedef std::function<void(uint16_t, uint8_t, uint8_t)> SwitchCallback;
    void SetSwitchCallback(SwitchCallback cb) { m_switchCallback = cb; }
    
private:
    uint8_t m_numChannels;
    std::vector<ChannelConfig> m_channels;
    std::map<uint16_t, uint8_t> m_nodeChannel;
    SwitchCallback m_switchCallback;
};

} // namespace utc

#endif // MULTI_CHANNEL_H