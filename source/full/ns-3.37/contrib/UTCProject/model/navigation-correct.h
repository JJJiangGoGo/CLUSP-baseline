#ifndef NAVIGATION_CORRECT_H
#define NAVIGATION_CORRECT_H

#include <cstdint>
#include <random>
#include <cmath>

namespace utc {

//==============================================================================
// 导航修正生成器
//==============================================================================

class NavigationCorrectionGenerator {
public:
    NavigationCorrectionGenerator()
        : m_correctionX(0),
          m_correctionY(0),
          m_correctionZ(0),
          m_velX(0),
          m_velY(0),
          m_velZ(0),
          m_lastTime(0),
          m_lastTimestampUs(0),
          m_confidence(10000)
    {
        m_rng.seed(std::random_device{}());
        m_distX = std::normal_distribution<double>(0.0, 5.0);
        m_distY = std::normal_distribution<double>(0.0, 5.0);
        m_distZ = std::normal_distribution<double>(0.0, 8.0);
        m_distVel = std::normal_distribution<double>(0.0, 2.0);
    }
    
    // 生成当前时刻的导航修正数据
    void GenerateCorrection(uint64_t timestampUs) {
        double now = timestampUs / 1e6;
        double dt = now - m_lastTime;
        if (dt < 0) dt = 0;
        
        m_correctionX += m_distX(m_rng) * std::sqrt(dt);
        m_correctionY += m_distY(m_rng) * std::sqrt(dt);
        m_correctionZ += m_distZ(m_rng) * std::sqrt(dt);
        m_velX = m_distVel(m_rng);
        m_velY = m_distVel(m_rng);
        m_velZ = m_distVel(m_rng);
        
        m_correctionX = std::max(-200.0, std::min(200.0, m_correctionX));
        m_correctionY = std::max(-200.0, std::min(200.0, m_correctionY));
        m_correctionZ = std::max(-300.0, std::min(300.0, m_correctionZ));
        
        m_confidence = static_cast<uint16_t>(9000 + 990 * std::sin(now * 0.5));
        m_lastTime = now;
        m_lastTimestampUs = timestampUs;
    }
    
    // Getters
    int32_t GetCorrectionX() const { return static_cast<int32_t>(m_correctionX * 100); }
    int32_t GetCorrectionY() const { return static_cast<int32_t>(m_correctionY * 100); }
    int32_t GetCorrectionZ() const { return static_cast<int32_t>(m_correctionZ * 100); }
    int32_t GetVelX() const { return static_cast<int32_t>(m_velX * 100); }
    int32_t GetVelY() const { return static_cast<int32_t>(m_velY * 100); }
    int32_t GetVelZ() const { return static_cast<int32_t>(m_velZ * 100); }
    uint32_t GetRefTimeUs() const { return m_lastTimestampUs; }
    uint16_t GetConfidence() const { return m_confidence; }
    
    // 重置
    void Reset() {
        m_correctionX = 0;
        m_correctionY = 0;
        m_correctionZ = 0;
        m_velX = 0;
        m_velY = 0;
        m_velZ = 0;
        m_lastTime = 0;
        m_confidence = 10000;
    }
    
private:
    // 注意：成员变量声明顺序必须与初始化列表顺序一致
    double m_correctionX;
    double m_correctionY;
    double m_correctionZ;
    double m_velX;
    double m_velY;
    double m_velZ;
    double m_lastTime;
    uint32_t m_lastTimestampUs;
    uint16_t m_confidence;
    
    std::mt19937_64 m_rng;
    std::normal_distribution<double> m_distX;
    std::normal_distribution<double> m_distY;
    std::normal_distribution<double> m_distZ;
    std::normal_distribution<double> m_distVel;
};

} // namespace utc

#endif // NAVIGATION_CORRECT_H