#ifndef LINK_THREAD_HPP
#define LINK_THREAD_HPP

#include "autoThread.hpp"

namespace buffer
{
    template<typename InputData, typename OutputData>
    class AThreadNode
    {
    private:
        std::shared_ptr<buffer::DataChannel<InputData>> input_channel_;
        std::shared_ptr<buffer::DataChannel<OutputData>> output_channel_;
        std::function<OutputData(const InputData&)> process_func_;
        std::unique_ptr<buffer::AutoThread<InputData, OutputData>> auto_thread_;
    public:
        using InputType  = InputData; 
        using OutputType = OutputData;
        template<typename F,
            std::enable_if_t<!std::is_same_v<std::decay_t<F>, AThreadNode>, int> = 0> 
        AThreadNode(F&& process_func) :
            process_func_(std::forward<F>(process_func)),
            output_channel_(std::make_shared<buffer::DataChannel<OutputData>>()){}
        std::shared_ptr<buffer::DataChannel<OutputData>> operator()(
            std::shared_ptr<buffer::DataChannel<InputData>> input_channel,
            std::atomic<bool>* should_exit_ptr,
            std::atomic<bool>* should_pause_ptr
        )
        {
            // /*
            if(input_channel) 
            {
                input_channel_ = std::move(input_channel);
                auto_thread_ = std::make_unique<buffer::AutoThread<InputData, OutputData>>(
                input_channel_.get(), 
                output_channel_.get(), 
                process_func_, *should_exit_ptr, *should_pause_ptr);
            }
            else //*/
            {    
                auto_thread_ = std::make_unique<buffer::AutoThread<InputData, OutputData>>(
                nullptr, 
                output_channel_.get(), 
                process_func_, *should_exit_ptr, *should_pause_ptr);
            }//*/
            return output_channel_;
        }
    };

    template<typename... Stages>
    class AThreadChain
    {
    public:
        template<typename... Ss,
            std::enable_if_t<std::is_constructible_v<std::tuple<Stages...>, Ss&&...>, int> = 0>
        explicit AThreadChain(Ss&&... stages) : stages_(std::forward<Ss>(stages)...){}

        template<typename In>
        auto Run(std::shared_ptr<buffer::DataChannel<In>> input_channel, 
            std::atomic<bool>* should_exit_ptr, 
            std::atomic<bool>* should_pause_ptr)
        {
            return RunImpl<0>(std::move(input_channel), 
                should_exit_ptr, 
                should_pause_ptr);
        }

        auto Run( 
            std::atomic<bool>* should_exit_ptr, 
            std::atomic<bool>* should_pause_ptr)
        {
            static_assert(sizeof...(Stages) > 0, "empty chain");
            using FirstStage = std::tuple_element_t<0, std::tuple<Stages...>>;
            using In = typename FirstStage::InputType;
        
            return RunImpl<0, In>(
                std::shared_ptr<buffer::DataChannel<In>>(), 
                should_exit_ptr, 
                should_pause_ptr
            );
        }
    private:
        template<std::size_t I, typename In>
        auto RunImpl(std::shared_ptr<buffer::DataChannel<In>> input_channel, 
            std::atomic<bool>* should_exit_ptr,
            std::atomic<bool>* should_pause_ptr)
        {
            if constexpr (I == sizeof...(Stages))
            {
                return std::move(input_channel);
            }
            else
            {
                auto output_channel = std::get<I>(stages_)(input_channel, should_exit_ptr, should_pause_ptr);
                return RunImpl<I+1>(std::move(output_channel), should_exit_ptr, should_pause_ptr);
            }
        }

        std::tuple<Stages...> stages_;
    };

    template<typename F>
    struct func_traits;

    template<typename R, typename Arg>
    struct func_traits<R(Arg)>
    {
        using InputType = Arg;
        using OutputType = R;
    };

    template<typename R, typename Arg>
    struct func_traits<R(*)(Arg)>
    {
        using InputType = Arg;
        using OutputType = R;
    };


    template<typename... Fs>
    auto MakeAThreadChain(Fs&&... fs)
    {
        return AThreadChain<
        AThreadNode<
            typename func_traits<std::decay_t<Fs>>::InputType, 
            typename func_traits<std::decay_t<Fs>>::OutputType>...>(
        AThreadNode<
            typename func_traits<std::decay_t<Fs>>::InputType, 
            typename func_traits<std::decay_t<Fs>>::OutputType>(std::forward<Fs>(fs))...);
    }
}
#endif


