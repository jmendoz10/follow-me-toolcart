#pragma once
#include <vector>
#include <cstring>
struct FakeQueue { std::vector<unsigned char> data;bool filled=false; };
using QueueHandle_t=FakeQueue*;
inline QueueHandle_t xQueueCreate(int,size_t size){auto* q=new FakeQueue;q->data.resize(size);return q;}
inline int xQueueOverwrite(QueueHandle_t q,const void* data){std::memcpy(q->data.data(),data,q->data.size());q->filled=true;return 1;}
inline int xQueueReceive(QueueHandle_t q,void* data,int){if(!q||!q->filled)return 0;std::memcpy(data,q->data.data(),q->data.size());q->filled=false;return 1;}
inline void vQueueDelete(QueueHandle_t q){delete q;}
