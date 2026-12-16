#ifndef SHIPMENT_H
#define SHIPMENT_H
#include <stdint.h>
#include <stdio.h>

typedef struct {
    int pallet;
    int cartons;
    int64_t start;
} pallet_notice_t;

typedef struct {
    int order;
    int pallet;
    int cartons;
    int dock;
    int correct_pallet;
    int complete_load;
} pickup_t;

static inline void print_pickup(const char *event, pickup_t pickup) {
    printf("%s\t%d\t%d\t%d\t%d\t%d\t%d\n", event, pickup.order, pickup.pallet,
           pickup.cartons, pickup.dock, pickup.correct_pallet, pickup.complete_load);
}
#endif
