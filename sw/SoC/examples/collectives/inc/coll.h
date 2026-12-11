// Libreria di collective per due nodi sopra il motore RDMA RoCEv2 di Simply-V.
// Le due schede eseguono lo stesso programma; il rank (0 o 1) si sceglie in compilazione: make RANK=0 / make RANK=1.
// Lunghezze delle collective (count) in interi a 32 bit, riduzione con la somma.
// Le funzioni che restituiscono int restituiscono SIMPLYV_OK oppure SIMPLYV_ERROR.

#ifndef COLL_H
#define COLL_H

#include <stdint.h>
#include "simplyv.h"
#include "rdma.h"

// Costanti usate sia dall'inizializzazione (main.c) sia dalla libreria (coll.c)
// RDMA register offsets in rdma.h already include +0x10000.
#define RDMA_BASEADDR   ((uintptr_t)_peripheral_CMAC_CSR_start)
// QP used by both ranks, to send and to receive (first QPN after the engine reset)
#define COLL_QPN        RDMA_FIRST_QPN

// FUNZIONI BASE

// Manda bytes byte (multiplo di 4) all'altro rank, nella posizione remote_off (multiplo di 64) del suo buffer RX
int coll_send(const uint32_t* data, uint32_t bytes, uint32_t remote_off);

// Aspetta che l'altro rank abbia scritto un messaggio di bytes byte nel buffer RX locale
int coll_wait(uint32_t bytes);

// Copia bytes byte dal buffer RX locale, a partire da rx_off, nell'array data
void coll_read(uint32_t* data, uint32_t bytes, uint32_t rx_off);

// COLLECTIVE

// Broadcast: il root manda buf (count interi) all'altro rank, che lo riceve in buf
int coll_bcast(uint32_t* buf, uint32_t count, uint32_t root);

// Reduce (somma): il root ottiene in recvbuf la somma elemento per elemento dei sendbuf dei due rank
int coll_reduce(const uint32_t* sendbuf, uint32_t* recvbuf, uint32_t count, uint32_t root);

// Allreduce (somma): entrambi i rank ottengono in recvbuf la somma elemento per elemento dei due sendbuf
int coll_allreduce(const uint32_t* sendbuf, uint32_t* recvbuf, uint32_t count);

// Allgather: ogni rank ha un pezzo di count interi; alla fine entrambi hanno in recvbuf (2 * count interi)
// il pezzo del rank 0 seguito da quello del rank 1
int coll_allgather(const uint32_t* sendbuf, uint32_t* recvbuf, uint32_t count);

#endif // COLL_H