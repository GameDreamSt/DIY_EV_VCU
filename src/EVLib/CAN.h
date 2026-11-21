
#include <stdint.h>
#include <vector>

class MCP2515;

struct CanFrame
{
  uint64_t ID;  // 32 bit CAN_ID + EFF/RTR/ERR flags
  uint8_t length;
  alignas(8) uint8_t data[8];
};

class CAN
{
  private:
    MCP2515 *mcp2515;
    std::vector<CanFrame> frameQueue;

  public:
    static bool printReceive;

    CAN() {}
    CAN(int chipSelectPin);
    ~CAN();

    void AddFrame(CanFrame canFrame);
    void AddFrame(int ID, uint8_t length, uint8_t *data);
    bool GetCanData(CanFrame &output);
    bool HasData();
    void Tick();
};