
#include "CAN.h"
#include "EVTime.h"
#include "SerialPrint.h"
#include "mcp2515.h" // autowp-mcp2515

#include <SPI.h>
#include <string>

using namespace std;

bool CAN::printReceive = false;

string ErrToStr(MCP2515::ERROR errType)
{
    switch (errType)
    {
    default:
        return "Unknown error code!";

    case MCP2515::ERROR_OK:
        return "No error";

    case MCP2515::ERROR_FAIL:
        return "Something failed!";

    case MCP2515::ERROR_ALLTXBUSY:
        return "All TX busy!";

    case MCP2515::ERROR_FAILINIT:
        return "Failed to initialize!";

    case MCP2515::ERROR_FAILTX:
        return "TX failure!";

    case MCP2515::ERROR_NOMSG:
        return "No message received";
    }
}

void PrintIfFail(MCP2515::ERROR errType, string error)
{
    if(errType != MCP2515::ERROR_OK)
        PrintSerialMessage("MCP2515 " + error + " " + ErrToStr(errType));
}

CAN::CAN(int chipSelectPin)
{
    mcp2515 = new MCP2515(chipSelectPin);
    busyTimestamp = 0;

    PrintIfFail(mcp2515->reset(), "reset failed!");
    PrintIfFail(mcp2515->setBitrate(CAN_SPEED::CAN_500KBPS, CAN_CLOCK::MCP_8MHZ), "setBirtate failed!");
    PrintIfFail(mcp2515->setNormalMode(), "setNormalMode failed!");
}

CAN::~CAN()
{
    delete mcp2515;
}

bool CAN::GetCanData(CanFrame &output)
{
    can_frame temp;
    MCP2515::ERROR errFlag = mcp2515->readMessage(&temp);

    if(temp.can_id == 0 || temp.can_dlc == 0 || errFlag == MCP2515::ERROR_NOMSG)
        return false;

    if (errFlag != MCP2515::ERROR_OK)
    {
        PrintIfFail(errFlag, "readMessage failed!");
        return false;
    }

    output.ID = temp.can_id;
    output.length = temp.can_dlc;
    for (int i = 0; i < output.length; i++)
        output.data[i] = temp.data[i];

    if (CAN::printReceive)
        PrintSerialMessage("Got CAN MSG ID: 0x" + IntToHex(output.ID) + " Bytes: " + BytesToString(output.data, output.length));

    return true;
}

void CAN::AddFrame(CanFrame canFrame)
{
    for(int i = 0; i < frameQueue.size(); i++)
    {
        if(frameQueue[i].ID == canFrame.ID)
        {
            PrintSerialMessage("CAN message got backed up! 0x" + IntToHex(canFrame.ID));
            return;
        }
    }

    frameQueue.push_back(canFrame);
    Tick();
}

void CAN::AddFrame(int ID, uint8_t length, uint8_t *data)
{
    CanFrame tempFrame{};
    tempFrame.ID = ID;
    tempFrame.length = length;
    for (int i = 0; i < length; i++)
        tempFrame.data[i] = data[i];
    AddFrame(tempFrame);
}

void CAN::Tick()
{
    if(frameQueue.size() == 0)
        return;

    float currentTime = GetTime();
    if(abs(currentTime - busyTimestamp) < CAN_BUSY_WAIT_TIME)
        return;
    
    can_frame tempFrame{};
    tempFrame.can_id = frameQueue[0].ID;
    tempFrame.can_dlc = frameQueue[0].length;
    for (int i = 0; i < tempFrame.can_dlc; i++)
        tempFrame.data[i] = frameQueue[0].data[i];
    MCP2515::ERROR errCode = mcp2515->sendMessage(&tempFrame);
    if(errCode == MCP2515::ERROR_ALLTXBUSY) // Wait a bit
    {
        busyTimestamp = currentTime + CAN_BUSY_WAIT_TIME;
        return;
    }
    
    PrintIfFail(errCode, "sendMessage failed!");
    frameQueue.erase(frameQueue.begin());
}