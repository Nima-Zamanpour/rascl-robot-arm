import pysoem


IFACE = "eth0"   # 之後改成你的 EtherCAT 網卡名稱


def main():

    print("Starting EtherCAT scan...")

    master = pysoem.Master()

    try:
        master.open(IFACE)

        num_slaves = master.config_init()

        if num_slaves <= 0:
            print("No EtherCAT slaves found.")
            return

        print(f"Found {num_slaves} slave(s)\n")

        for i, slave in enumerate(master.slaves):

            print(f"Slave {i}")
            print(f"Name: {slave.name}")
            print(f"Manufacturer ID: {slave.man}")
            print(f"Product ID: {slave.id}")
            print("-" * 30)

    except Exception as e:
        print(f"Error: {e}")

    finally:
        master.close()
        print("Scan finished.")


if __name__ == "__main__":
    main()